/* v1调试桥：TCP3333 <-> UART1，不运行比赛任务、雷达或PC规划。 */
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/uart.h"

#define LINK_UART UART_NUM_1
static int client=-1;
static void uart_send(const char *s) { uart_write_bytes(LINK_UART,s,strlen(s)); }
static void disconnect_client(void)
{
    if(client>=0) { close(client); client=-1; uart_send("DBG,0,STOP\n"); }
}
static bool send_all(const char *s,size_t n)
{
    size_t sent=0;
    while(sent<n) {
        int r=send(client,s+sent,n-sent,0);
        if(r<=0) return false;
        sent+=(size_t)r;
    }
    return true;
}
void app_main(void)
{
    esp_err_t err=nvs_flash_init();
    if(err==ESP_ERR_NVS_NO_FREE_PAGES||err==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase()); ESP_ERROR_CHECK(nvs_flash_init());
    } else ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init()); ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&init));
    wifi_config_t wifi={.ap={.ssid="RobotCar-ESP32S3",.password="robotcar123",.channel=1,
                            .max_connection=2,.authmode=WIFI_AUTH_WPA2_PSK}};
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,&wifi)); ESP_ERROR_CHECK(esp_wifi_start());
    uart_config_t uart={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(LINK_UART,&uart));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART,17,18,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART,4096,2048,0,NULL,0));
    int server=socket(AF_INET,SOCK_STREAM,IPPROTO_IP); configASSERT(server>=0);
    int yes=1; setsockopt(server,SOL_SOCKET,SO_REUSEADDR,&yes,sizeof(yes));
    struct sockaddr_in address={.sin_family=AF_INET,.sin_port=htons(3333),.sin_addr.s_addr=htonl(INADDR_ANY)};
    configASSERT(bind(server,(struct sockaddr *)&address,sizeof(address))==0);
    configASSERT(listen(server,1)==0); fcntl(server,F_SETFL,O_NONBLOCK);
    char incoming[192],outgoing[192]; unsigned used=0,out_used=0; bool drop=false,out_drop=false;
    ESP_LOGI("debug","v1 debug bridge: TCP3333, TX17/RX18, 115200; no autonomous task");
    for(;;) {
        if(client<0) {
            client=accept(server,NULL,NULL);
            if(client>=0) {
                fcntl(client,F_SETFL,O_NONBLOCK);
                setsockopt(client,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof(yes));
                setsockopt(client,SOL_SOCKET,SO_KEEPALIVE,&yes,sizeof(yes));
                int idle=3,interval=1,count=3;
                setsockopt(client,IPPROTO_TCP,TCP_KEEPIDLE,&idle,sizeof(idle));
                setsockopt(client,IPPROTO_TCP,TCP_KEEPINTVL,&interval,sizeof(interval));
                setsockopt(client,IPPROTO_TCP,TCP_KEEPCNT,&count,sizeof(count));
                used=0; drop=false;
            }
        }
        uint8_t bytes[256];
        int n=uart_read_bytes(LINK_UART,bytes,sizeof(bytes),0);
        for(int i=0;i<n;++i) {
            char c=(char)bytes[i];
            if(c=='\n') {
                if(!out_drop&&client>=0) {
                    outgoing[out_used++]='\n';
                    if(!send_all(outgoing,out_used)) disconnect_client();
                }
                out_used=0; out_drop=false;
            } else if(!out_drop) {
                if(out_used<sizeof(outgoing)-1) outgoing[out_used++]=c; else out_drop=true;
            }
        }
        if(client>=0) {
            n=recv(client,bytes,sizeof(bytes),0);
            if(n==0||(n<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK)) disconnect_client();
            for(int i=0;i<n;++i) {
                char c=(char)bytes[i];
                if(c=='\n') {
                    if(!drop&&used>=4&&!memcmp(incoming,"DBG,",4)) {
                        incoming[used++]='\n'; incoming[used]=0; uart_send(incoming);
                    } else if(client>=0) {
                        const char *error="DEBUG,0,ERROR,BAD_FRAME\n";
                        if(!send_all(error,strlen(error))) disconnect_client();
                    }
                    used=0; drop=false;
                } else if(c!='\r'&&!drop) {
                    if(c>=32&&c<=126&&used<sizeof(incoming)-2) incoming[used++]=c; else drop=true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10)); /* 即使串口持续来数据，也让Idle任务得到运行。 */
    }
}
