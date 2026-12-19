#include "bridge.h"
#include "logstore.h"
#include "qr_decode.h"
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>
#include "esp_camera.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static QueueHandle_t requests;
static struct quirc *decoder;
static atomic_int camera_state;
static atomic_uint frames;
static atomic_bool streaming;
static atomic_bool scan_active;
static atomic_uint active_ticket;
static uint32_t stream_seq;
typedef struct {
    enum { SCAN_TASK, SNAPSHOT, STREAM_WAKE } kind;
    uint32_t ticket;
} camera_request_t;
#define PREVIEW_W 160U
#define PREVIEW_H 120U
static uint8_t preview_pixels[PREVIEW_W*PREVIEW_H];
static unsigned preview_fail;

static unsigned long stamp_ms(void)
{
    return (unsigned long)(xTaskGetTickCount()*portTICK_PERIOD_MS);
}

static void put_u16le(uint8_t *p,uint16_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
}
static void put_u32le(uint8_t *p,uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}

/* 4x4 average VGA grayscale to a 160x120 focusing preview; returns rolling checksum. */
static uint32_t make_preview(const camera_fb_t *fb)
{
    uint32_t sum=0;
    size_t k=0;
    for (unsigned y=0;y<PREVIEW_H;y++) {
        for (unsigned x=0;x<PREVIEW_W;x++) {
            unsigned block=0;
            for (unsigned dy=0;dy<4U;dy++) {
                const uint8_t *row=fb->buf+(4U*y+dy)*QR_WIDTH;
                for (unsigned dx=0;dx<4U;dx++) block+=row[4U*x+dx];
            }
            uint8_t v=(uint8_t)((block+8U)>>4);
            preview_pixels[k++]=v;
            sum=(sum<<5)-sum+v;
        }
    }
    return sum;
}

/* One 160x120 preview frame for focusing over the USB-UART:
 * 24-byte little-endian header "CAM1", u16 w, u16 h, u32 seq, u32 ms,
 * u32 payload_len, u32 rolling checksum; then GRAY8 rows. Each output pixel
 * is the 4x4 average of the original VGA grayscale frame. */
static void stream_preview_once(void)
{
    camera_fb_t *fb=esp_camera_fb_get();
    bool valid=fb && fb->format==PIXFORMAT_GRAYSCALE && fb->width==QR_WIDTH &&
               fb->height==QR_HEIGHT && fb->len==QR_WIDTH*QR_HEIGHT;
    if (!valid) {
        camera_state=3;
        /* Only the first few failures are reported: enough to tell "no frame at
         * all" (fb==NULL) from "frame with unexpected format". */
        if (preview_fail<6U) {
            const sensor_t *s=esp_camera_sensor_get();
            ESP_LOGW("preview","fail#%u fb=%p fmt=%d %ux%u len=%u pid=0x%02x",
                     preview_fail,(void *)fb,fb?(int)fb->format:-1,
                     fb?(int)fb->width:0,fb?(int)fb->height:0,
                     fb?(unsigned)fb->len:0U,s?(unsigned)s->id.PID:0U);
            preview_fail++;
        }
        if (fb) esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(20));
        return;
    }
    camera_state=2;
    frames++;
    uint32_t sum=make_preview(fb);
    esp_camera_fb_return(fb);
    uint8_t header[24]={'C','A','M','1'};
    put_u16le(header+4,PREVIEW_W);
    put_u16le(header+6,PREVIEW_H);
    put_u32le(header+8,++stream_seq);
    put_u32le(header+12,(uint32_t)(xTaskGetTickCount()*portTICK_PERIOD_MS));
    put_u32le(header+16,(uint32_t)sizeof preview_pixels);
    put_u32le(header+20,sum);
    preview_write(header,sizeof header);
    preview_write(preview_pixels,sizeof preview_pixels);
}

void scanner_status(void)
{
    static const char *const status[]={"INIT","ERROR","READY","NO_FRAME"};
    char msg[112];
    int n=snprintf(msg,sizeof msg,"[CAM] %s frames=%u vsync=1 href=2 pwdn=14 rst=21 uart=6,7\r\n",
                   status[atomic_load(&camera_state)],atomic_load(&frames));
    if (n>0 && n<sizeof msg) ble_send((const uint8_t *)msg,(size_t)n);
}

/* A live sensor that produces no frame is almost always a broken parallel bus.
 * Count level transitions on every DVP line over ~20 ms: a running sensor keeps
 * PCLK, HREF and D0-D7 busy, while a dead wire stays parked. */
static void probe_camera_pins(void)
{
    static const int pins[]={11,9,8,10,12,18,17,16,13,1,2};
    static const char *const names[]={"D0","D1","D2","D3","D4","D5","D6","D7",
                                      "PCLK","VSYNC","HREF"};
    enum { LINES=11, SAMPLES=4000 };
    unsigned edges[LINES]={0};
    int last[LINES];
    for (int i=0;i<LINES;i++) last[i]=-1;
    for (unsigned n=0;n<SAMPLES;n++) {
        for (int i=0;i<LINES;i++) {
            const int v=gpio_get_level(pins[i]);
            if (last[i]>=0 && v!=last[i]) edges[i]++;
            last[i]=v;
        }
        esp_rom_delay_us(5);
    }
    char msg[240];
    int len=0;
    for (int i=0;i<LINES && len<(int)sizeof msg-16;i++)
        len+=snprintf(msg+len,sizeof msg-(size_t)len,"%s=%u ",names[i],edges[i]);
    ESP_LOGW("pins","%s",msg);
    /* Pull test on the two sync lines. A floating (broken) wire follows the
     * internal pull; a driven line ignores it. */
    gpio_set_pull_mode(1,GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(2,GPIO_PULLUP_ONLY);
    esp_rom_delay_us(200);
    const int vs_up=gpio_get_level(1), hs_up=gpio_get_level(2);
    gpio_set_pull_mode(1,GPIO_PULLDOWN_ONLY);
    gpio_set_pull_mode(2,GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(200);
    const int vs_dn=gpio_get_level(1), hs_dn=gpio_get_level(2);
    gpio_set_pull_mode(1,GPIO_FLOATING);
    gpio_set_pull_mode(2,GPIO_FLOATING);
    esp_rom_delay_us(200);
    ESP_LOGW("pins","pull-up vsync=%d href=%d pull-down vsync=%d href=%d",
             vs_up,hs_up,vs_dn,hs_dn);
}

static bool camera_start(void)
{
    /* ATK-OV2640 uses the module clock. UART1 remains on 6/7. */
    const camera_config_t camera = {
        .pin_pwdn=14, .pin_reset=21, .pin_xclk=-1, .xclk_freq_hz=12000000,
        .pin_sccb_sda=4, .pin_sccb_scl=5, .sccb_i2c_port=-1,
        .pin_d0=11, .pin_d1=9, .pin_d2=8, .pin_d3=10,
        .pin_d4=12, .pin_d5=18, .pin_d6=17, .pin_d7=16,
        .pin_vsync=1, .pin_href=2, .pin_pclk=13,
        .pixel_format=PIXFORMAT_GRAYSCALE, .frame_size=FRAMESIZE_VGA,
        .fb_count=2, .fb_location=CAMERA_FB_IN_PSRAM, .grab_mode=CAMERA_GRAB_LATEST
    };
    if (!decoder) decoder=quirc_new();
    if (!decoder || quirc_resize(decoder,QR_WIDTH,QR_HEIGHT)!=0) return false;

    for (unsigned attempt=1; attempt<=5U; ++attempt) {
        esp_err_t err=esp_camera_init(&camera);
        if (err==ESP_OK) return true;
        logstore_printf("camera init failed attempt=%u err=0x%x", attempt, (unsigned)err);
        esp_camera_deinit();
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    return false;
}

static bool read_frame(char *out)
{
    camera_fb_t *fb=esp_camera_fb_get();
    if (!fb) { camera_state=3; return false; }
    bool valid=fb->format==PIXFORMAT_GRAYSCALE && fb->width==QR_WIDTH &&
               fb->height==QR_HEIGHT && fb->len==QR_WIDTH*QR_HEIGHT;
    camera_state=valid?2:3;
    if (valid) frames++;
    bool found = valid && qr_decode_frame(decoder, fb->buf, out);
    esp_camera_fb_return(fb);
    return found;
}

static void scan_task(void *unused)
{
    while (!camera_start()) {
        camera_state=1;
        logstore_printf("camera retry cycle failed; retrying");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    probe_camera_pins();
    camera_fb_t *probe=esp_camera_fb_get();
    camera_state=probe && probe->format==PIXFORMAT_GRAYSCALE && probe->width==QR_WIDTH &&
                 probe->height==QR_HEIGHT && probe->len==QR_WIDTH*QR_HEIGHT ? 2 : 3;
    if (camera_state==2) frames++;
    if (probe) esp_camera_fb_return(probe);
    for (;;) {
        if (atomic_load(&streaming)) {
            stream_preview_once();
            continue;
        }
        camera_request_t request;
        if (xQueueReceive(requests,&request,pdMS_TO_TICKS(20U))!=pdTRUE) continue;
        if (request.kind==STREAM_WAKE) continue;
        if (request.kind==SCAN_TASK) {
            atomic_store(&active_ticket,request.ticket);
            atomic_store(&scan_active,true);
            logstore_printf("[%lu] scan %08lX begin", stamp_ms(), (unsigned long)request.ticket);
        }
        if (request.kind==SNAPSHOT) {
            camera_fb_t *fb=esp_camera_fb_get();
            bool valid=fb && fb->format==PIXFORMAT_GRAYSCALE && fb->width==QR_WIDTH &&
                       fb->height==QR_HEIGHT && fb->len==QR_WIDTH*QR_HEIGHT;
            if (!fb) camera_state=3;
            else if (!valid) camera_state=3;
            else camera_state=2;
            if (!valid) {
                const char *err="[IMG] NO_FRAME\r\n";
                ble_send((const uint8_t *)err,strlen(err));
                if (fb) esp_camera_fb_return(fb);
                continue;
            }
            frames++;
            uint32_t sum=make_preview(fb);
            esp_camera_fb_return(fb);
            char head[96];
            int n=snprintf(head,sizeof head,"[IMG] GRAY8 %ux%u LEN=%u SUM=%08lX\r\n",
                           (unsigned)PREVIEW_W,(unsigned)PREVIEW_H,(unsigned)sizeof preview_pixels,
                           (unsigned long)sum);
            if (n>0 && n<(int)sizeof head) {
                ble_send((const uint8_t *)head,(size_t)n);
                ble_send(preview_pixels,sizeof preview_pixels);
                const char *end="\r\n[IMG_END]\r\n";
                ble_send((const uint8_t *)end,strlen(end));
            }
            continue;
        }
        TickType_t start=xTaskGetTickCount();
        char last[16]={0}, now[16], line[35];
        camera_fb_t *old=esp_camera_fb_get(); /* discard pre-request image */
        if (old) esp_camera_fb_return(old);
        while (xTaskGetTickCount()-start < pdMS_TO_TICKS(7000) && !atomic_load(&streaming)) {
            if (uxQueueMessagesWaiting(requests)) break;
            if (!read_frame(now)) last[0]=0;
            else if (!strcmp(last,now) && scan_reply_format(line,request.ticket,now)) {
                if (uxQueueMessagesWaiting(requests) || xTaskGetTickCount()-start >= pdMS_TO_TICKS(7000)) break;
                line[33]='\n';
                uart_write_bytes(UART_NUM_1,line,34);
                line[33]=0;
                logstore_printf("[%lu] %s", stamp_ms(), line);
                break;
            } else memcpy(last,now,sizeof(last));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        atomic_store(&scan_active,false);
    }
}

void scanner_start(void)
{
    requests=xQueueCreate(1,sizeof(camera_request_t));
    if (!requests || xTaskCreate(scan_task,"qr",24576,NULL,3,NULL)!=pdPASS) {
        camera_state=1;
        puts("QR scanner task unavailable");
    }
}
void scanner_request(uint32_t id)
{
    if (atomic_load(&scan_active) && atomic_load(&active_ticket)==id) return;
    atomic_store(&streaming,false);
    camera_request_t request = { .kind = SCAN_TASK, .ticket = id };
    if (requests) xQueueOverwrite(requests,&request);
}
void scanner_snapshot_request(void)
{
    camera_request_t request = { .kind = SNAPSHOT };
    if (requests) xQueueSend(requests,&request,0);
}
void scanner_stream_set(bool enable)
{
    atomic_store(&streaming,enable);
    if (enable && requests) {
        camera_request_t request = { .kind = STREAM_WAKE };
        xQueueSend(requests,&request,0);
    }
}
