/****************************************Copyright (c)************************************************
**                                      [艾克姆科技]
**                                        IIKMSIK 
**                            官方店铺：https://acmemcu.taobao.com
**                            官方论坛：http://www.e930bbs.com
**                                   
**--------------File Info-----------------------------------------------------------------------------
** File name         : main.c
** Last modified Date: 2020-10-9        
** Last Version      :		   
** Descriptions      : 使用的SDK版本-SDK_17.0.2
**						
**----------------------------------------------------------------------------------------------------
** Created by        : [艾克姆]Macro Peng
** Created date      : 2019-7-27
** Version           : 1.0
** Descriptions      : 本例在 实验7-1：加入连接参数更新 的基础上修改:
** Descriptions      : 实现串口透传主机
**---------------------------------------------------------------------------------------------------*/
//引用的C库头文件
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "nordic_common.h"
#include "app_error.h"
#include "app_uart.h"
//APP定时器需要引用的头文件
#include "app_timer.h"
#include "app_util.h"
#include "bsp_btn_ble.h"
#include "ble.h"
//SoftDevice handler configuration需要引用的头文件
#include "nrf_sdh.h"
#include "nrf_sdh_ble.h"
#include "nrf_sdh_soc.h"
#include "ble_srv_common.h"
//GATT需要引用的头文件
#include "nrf_ble_gatt.h"
//DB发现模块需要引用的头文件
#include "ble_db_discovery.h"

#include "nrf_pwr_mgmt.h"
#include "nrf_ble_scan.h"
#include "ble_uarts_c.h"

//Log需要引用的头文件
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"

#if defined (UART_PRESENT)
#include "nrf_uart.h"
#endif
#if defined (UARTE_PRESENT)
#include "nrf_uarte.h"
#endif
#include "app_uart.h"

#define APP_BLE_OBSERVER_PRIO   3   //应用程序BLE事件监视者优先级，应用程序不能修改该数值
#define APP_BLE_CONN_CFG_TAG    1   //SoftDevice BLE配置标志                                                                   
NRF_BLE_SCAN_DEF(m_scan);           //定义名称为m_scan的扫描器实例                                             

#define UART_TX_BUF_SIZE 256       //串口发送软件缓存大小（字节数）
#define UART_RX_BUF_SIZE 256       //串口接收软件缓存大小（字节数）

//定义操作码和句柄的长度
#define OPCODE_LENGTH 1
#define HANDLE_LENGTH 2
//串口服务可以传输到对端设备的最大数据长度（字节数）
static uint16_t m_ble_uarts_max_data_len = BLE_GATT_ATT_MTU_DEFAULT - OPCODE_LENGTH - HANDLE_LENGTH;

//定义串口透传客户端实例
BLE_UARTS_C_DEF(m_ble_uarts_c);  
NRF_BLE_GATT_DEF(m_gatt);        //定义名称为m_gatt的GATT模块实例
BLE_DB_DISCOVERY_DEF(m_db_disc); //定义名称为m_db_disc的DB发现模块实例 
//定义名称为m_ble_gatt_queue的GATT队列实例
NRF_BLE_GQ_DEF(m_ble_gatt_queue,                                       
               NRF_SDH_BLE_CENTRAL_LINK_COUNT,
               NRF_BLE_GQ_QUEUE_SIZE);
                                          


//设备名称数组  英文名称
//static char const m_target_periph_name[] = "BLE_UartApp";
//设备名称数组  中文名称：艾克姆串口透传
static char const m_target_periph_name[] = "SmartGrid_Slave";


//扫描参数
static ble_gap_scan_params_t const m_scan_param =
{
    .active        = 0x01,//使用主动扫描
    .interval      = NRF_BLE_SCAN_SCAN_INTERVAL,//扫描间隔设置为：160*0.625ms = 100ms
    .window        = NRF_BLE_SCAN_SCAN_WINDOW,//扫描窗口设置为：80*0.625ms = 50ms
    .filter_policy = BLE_GAP_SCAN_FP_ACCEPT_ALL,//接收除了不是发给本机的定向广播之外的所有广播数据
    .timeout       = 0,//扫描超时时间设置为0，即扫描不超时
    .scan_phys     = BLE_GAP_PHY_1MBPS,// 1 Mbps PHY
};


//启动扫描
static void scan_start(void)
{
    ret_code_t ret;
    //启动扫描器m_scan
    ret = nrf_ble_scan_start(&m_scan);
    APP_ERROR_CHECK(ret);
    //设置指示灯
    ret = bsp_indication_set(BSP_INDICATE_SCANNING);
    APP_ERROR_CHECK(ret);
}
//应用程序扫描事件处理函数
static void scan_evt_handler(scan_evt_t const * p_scan_evt)
{
	  ret_code_t err_code;
	
	  //翻转LED指示灯D4的状态，指示扫描到设备
	  nrf_gpio_pin_toggle(LED_4);
    //判断事件类型
    switch(p_scan_evt->scan_evt_id)
    {
         //连接错误事件
			   case NRF_BLE_SCAN_EVT_CONNECTING_ERROR:
         {
              err_code = p_scan_evt->params.connecting_err.err_code;
              APP_ERROR_CHECK(err_code);
         } break;
			
			   //扫描数据匹配过滤器，打印匹配信息
			   case NRF_BLE_SCAN_EVT_FILTER_MATCH:
         {
					   ble_gap_evt_adv_report_t const * p_adv =
                               p_scan_evt->params.filter_match.p_adv_report;
             UNUSED_VARIABLE(p_adv);
             //打印出MAC地址区分不同的从机
						 //printf("MAC ADDR:%02X%02X%02X%02X%02X%02X ",
                      //p_adv->peer_addr.addr[0],
                      //p_adv->peer_addr.addr[1],
                      //p_adv->peer_addr.addr[2],
                      //p_adv->peer_addr.addr[3],
                      //p_adv->peer_addr.addr[4],
                      //p_adv->peer_addr.addr[5]
                      //); 
					   //printf("device name filter match\r\n");
         } break;
	 
				 //扫描超时事件
         case NRF_BLE_SCAN_EVT_SCAN_TIMEOUT:
         {
             NRF_LOG_INFO("Scan timed out.");
					   //重启扫描
             scan_start();
         } break;

         default:
             break;
    }
}

//扫描初始化
static void scan_init(void)
{
    ret_code_t          err_code;
	  //定义扫描初始化结构体变量
    nrf_ble_scan_init_t init_scan;
	  
	
    //先清零扫描初始化结构体，再配置
    memset(&init_scan, 0, sizeof(init_scan));
    //自动连接设置为false
    init_scan.connect_if_match = true;
	  //使用初始化结构体中的扫描参数配置扫描器，这里p_scan_param指向定义的扫描参数
	  init_scan.p_scan_param     = &m_scan_param;
    //conn_cfg_tag设置为1
    init_scan.conn_cfg_tag     = APP_BLE_CONN_CFG_TAG;
    //初始化扫描器
    err_code = nrf_ble_scan_init(&m_scan, &init_scan, scan_evt_handler);
    APP_ERROR_CHECK(err_code);
	
    APP_ERROR_CHECK(err_code);
		//向扫描器添加设备名称过滤器
		err_code = nrf_ble_scan_filter_set(&m_scan,
                                       SCAN_NAME_FILTER,
                                       m_target_periph_name);
    APP_ERROR_CHECK(err_code);

		//使能UUID过滤器
	  err_code = nrf_ble_scan_filters_enable(&m_scan,
                                           NRF_BLE_SCAN_NAME_FILTER,
                                          false);
		//检查函数返回值
    APP_ERROR_CHECK(err_code);
}

//初始化指示灯
static void leds_init(void)
{
    ret_code_t err_code;
    //初始化BSP指示灯
    err_code = bsp_init(BSP_INIT_LEDS, NULL);
    APP_ERROR_CHECK(err_code);
}

//空闲状态处理函数。如果没有挂起的日志操作，则睡眠直到下一个事件发生后唤醒系统
static void idle_state_handle(void)
{
    //处理挂起的log
	  if (NRF_LOG_PROCESS() == false)
    {
        //运行电源管理，该函数需要放到主循环里面执行
			  nrf_pwr_mgmt_run();
    }
}

//串口事件回调函数，串口初始化时注册，该函数中判断事件类型并进行处理
//当接收的数据长度达到设定的最大值或者接收到换行符后，则认为一包数据接收完成，之后将接收的数据发送给从机
static volatile uint32_t uart_communication_errors, uart_fifo_errors, uart_tx_errors;

void uart_event_handle(app_uart_evt_t * p_event)
{
    static uint8_t data_array[BLE_UARTS_MAX_DATA_LEN];
    static uint16_t index = 0;
    uint32_t ret_val;
	
	  //判断事件类型
    switch (p_event->evt_type)
    {
        case APP_UART_DATA_READY:
            if (app_uart_get(&data_array[index]) != NRF_SUCCESS) break;
            index++;
            //串口数据接收完成
            if ((data_array[index - 1] == '\n') || (index >= (m_ble_uarts_max_data_len)))
            {
                NRF_LOG_DEBUG("Ready to send data over BLE UARTS");
                NRF_LOG_HEXDUMP_DEBUG(data_array, index);
                //发送数据给从机
                do
                {
                    ret_val = ble_uarts_c_string_send(&m_ble_uarts_c, data_array, index);
                    if ( (ret_val != NRF_ERROR_INVALID_STATE) && (ret_val != NRF_ERROR_RESOURCES) )
                    {
                        APP_ERROR_CHECK(ret_val);
                    }
                } while (ret_val == NRF_ERROR_RESOURCES);//如发送队列空间不足，一直执行发送操作

                index = 0;
            }
            break;
			
			  //通讯错误事件，进入错误处理
        case APP_UART_COMMUNICATION_ERROR:
            uart_communication_errors++;
            index = 0;
            break;
        //FIFO错误事件，进入错误处理
        case APP_UART_FIFO_ERROR:
            uart_fifo_errors++;
            index = 0;
            break;

        default:
            break;
    }
}
//串口配置
void uart_config(void)
{
	uint32_t err_code;
	
	//定义串口通讯参数配置结构体并初始化
  const app_uart_comm_params_t comm_params =
  {
    RX_PIN_NUMBER,//定义uart接收引脚
    TX_PIN_NUMBER,//定义uart发送引脚
    RTS_PIN_NUMBER,//定义uart RTS引脚，流控关闭后虽然定义了RTS和CTS引脚，但是驱动程序会忽略，不会配置这两个引脚，两个引脚仍可作为IO使用
    CTS_PIN_NUMBER,//定义uart CTS引脚
    APP_UART_FLOW_CONTROL_DISABLED,//关闭uart硬件流控
    false,//禁止奇偶检验
    NRF_UART_BAUDRATE_115200//uart波特率设置为115200bps
  };
  //初始化串口，注册串口事件回调函数
  APP_UART_FIFO_INIT(&comm_params,
                         UART_RX_BUF_SIZE,
                         UART_TX_BUF_SIZE,
                         uart_event_handle,
                         APP_IRQ_PRIORITY_LOWEST,
                         err_code);

  APP_ERROR_CHECK(err_code);
	
}
//GATT事件处理函数，该函数中处理MTU交换事件
void gatt_evt_handler(nrf_ble_gatt_t * p_gatt, nrf_ble_gatt_evt_t const * p_evt)
{
    //如果是MTU交换事件
	  if (p_evt->evt_id == NRF_BLE_GATT_EVT_ATT_MTU_UPDATED)
    {
        NRF_LOG_INFO("ATT MTU exchange completed.");
        //设置串口透传服务的有效数据长度（MTU-opcode-handle=MTU大小-1-2）
        m_ble_uarts_max_data_len = p_evt->params.att_mtu_effective - OPCODE_LENGTH - HANDLE_LENGTH;
        NRF_LOG_INFO("Ble UARTS max data length set to 0x%X(%d)", m_ble_uarts_max_data_len, m_ble_uarts_max_data_len);
    }
}

//初始化GATT程序模块，设置默认MTU大小
void gatt_init(void)
{
    ret_code_t err_code;
    //初始化GATT程序模块
    err_code = nrf_ble_gatt_init(&m_gatt, gatt_evt_handler);
    APP_ERROR_CHECK(err_code);
    //设置ATT MTU的大小,这里设置的值为247
    err_code = nrf_ble_gatt_att_mtu_central_set(&m_gatt, NRF_SDH_BLE_GATT_MAX_MTU_SIZE);
    APP_ERROR_CHECK(err_code);
}
//BLE事件处理函数
static void ble_evt_handler(ble_evt_t const * p_ble_evt, void * p_context)
{
    ret_code_t            err_code;
    ble_gap_evt_t const * p_gap_evt = &p_ble_evt->evt.gap_evt;

    //判断事件类型
    switch (p_ble_evt->header.evt_id)
    {
        case BLE_GAP_EVT_CONNECTED://建立连接事件
            //分配特征句柄
				    err_code = ble_uarts_c_handles_assign(&m_ble_uarts_c, p_ble_evt->evt.gap_evt.conn_handle, NULL);
            APP_ERROR_CHECK(err_code);

				    //设置指示灯
				    err_code = bsp_indication_set(BSP_INDICATE_CONNECTED);
            APP_ERROR_CHECK(err_code);
				    
				    //启动服务发现，串口透传客户端会等待发现完成事件
            err_code = ble_db_discovery_start(&m_db_disc, p_ble_evt->evt.gap_evt.conn_handle);
            APP_ERROR_CHECK(err_code);
            break;

        case BLE_GAP_EVT_DISCONNECTED://断开连接事件
            //重启扫描
				    scan_start();
				    //LOG输出断开连接原因
            NRF_LOG_INFO("Disconnected. conn_handle: 0x%x, reason: 0x%x",
                         p_gap_evt->conn_handle,
                         p_gap_evt->params.disconnected.reason);
            break;

        case BLE_GAP_EVT_TIMEOUT://建立连接超时事件
            if (p_gap_evt->params.timeout.src == BLE_GAP_TIMEOUT_SRC_CONN)
            {
                //LOG输出提示信息
							  NRF_LOG_INFO("Connection Request timed out.");
            }
            break;
						
				 case BLE_GAP_EVT_SEC_PARAMS_REQUEST:
            //不支持配对
            err_code = sd_ble_gap_sec_params_reply(p_ble_evt->evt.gap_evt.conn_handle, BLE_GAP_SEC_STATUS_PAIRING_NOT_SUPP, NULL, NULL);
            APP_ERROR_CHECK(err_code);
            break;
				 
				 case BLE_GAP_EVT_CONN_PARAM_UPDATE_REQUEST://连接参数更新请求
            //接受对端设备的连接参数更新请求
            err_code = sd_ble_gap_conn_param_update(p_gap_evt->conn_handle,
                                                    &p_gap_evt->params.conn_param_update_request.conn_params);
            APP_ERROR_CHECK(err_code);
            break;
				 
				//PHY请求事件		
				case BLE_GAP_EVT_PHY_UPDATE_REQUEST:
        {
            NRF_LOG_DEBUG("PHY update request.");
			      ble_gap_phys_t const phys =
            {
                .rx_phys = BLE_GAP_PHY_AUTO,
                .tx_phys = BLE_GAP_PHY_AUTO,
            };
			      //响应从机PHY请求
            err_code = sd_ble_gap_phy_update(p_ble_evt->evt.gap_evt.conn_handle, &phys);
            APP_ERROR_CHECK(err_code);
        } break;
        case BLE_GATTC_EVT_TIMEOUT:
            // Disconnect on GATT Client timeout event.
            NRF_LOG_DEBUG("GATT Client Timeout.");
            err_code = sd_ble_gap_disconnect(p_ble_evt->evt.gattc_evt.conn_handle,
                                             BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
            APP_ERROR_CHECK(err_code);
            break;

        case BLE_GATTS_EVT_TIMEOUT:
            // Disconnect on GATT Server timeout event.
            NRF_LOG_DEBUG("GATT Server Timeout.");
            err_code = sd_ble_gap_disconnect(p_ble_evt->evt.gatts_evt.conn_handle,
                                             BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
            APP_ERROR_CHECK(err_code);
            break;
        default:
            break;
    }
}

//初始化BLE协议栈
static void ble_stack_init(void)
{
    ret_code_t err_code;
    //请求使能SoftDevice，该函数中会根据sdk_config.h文件中低频时钟的设置来配置低频时钟
    err_code = nrf_sdh_enable_request();
    APP_ERROR_CHECK(err_code);
    
    //定义保存应用程序RAM起始地址的变量
    uint32_t ram_start = 0;
	  //使用sdk_config.h文件的默认参数配置协议栈，获取应用程序RAM起始地址，保存到变量ram_start
    err_code = nrf_sdh_ble_default_cfg_set(APP_BLE_CONN_CFG_TAG, &ram_start);
    APP_ERROR_CHECK(err_code);

    //使能BLE协议栈
    err_code = nrf_sdh_ble_enable(&ram_start);
    APP_ERROR_CHECK(err_code);
	  //注册BLE事件回调函数
	  NRF_SDH_BLE_OBSERVER(m_ble_observer, APP_BLE_OBSERVER_PRIO, ble_evt_handler, NULL);
}

//初始化电源管理模块
static void power_management_init(void)
{
    ret_code_t err_code;
	  //初始化电源管理
    err_code = nrf_pwr_mgmt_init();
	  //检查函数返回的错误代码
    APP_ERROR_CHECK(err_code);
}

static void log_init(void)
{
    //初始化log程序模块
	  ret_code_t err_code = NRF_LOG_INIT(NULL);
    APP_ERROR_CHECK(err_code);
    //设置log输出终端（根据sdk_config.h中的配置设置输出终端为UART或者RTT）
    NRF_LOG_DEFAULT_BACKENDS_INIT();
}

//初始化APP定时器模块
static void timers_init(void)
{
    //初始化APP定时器模块
    ret_code_t err_code = app_timer_init();
	  //检查返回值
    APP_ERROR_CHECK(err_code);

    //加入创建用户定时任务的代码，创建用户定时任务。 
}

//DB发现模块事件处理函数，这里将事件转发给各个服务，本例只有串口透传服务，因此只转发给串口透传
static void db_disc_handler(ble_db_discovery_evt_t * p_evt)
{
  //事件转发给串口透传服务
	ble_uarts_c_on_db_disc_evt(&m_ble_uarts_c, p_evt);
	//如果有其他服务，这里添加转发给服务的函数
}

//初始化DB发现模块
static void db_discovery_init(void)
{
	  //定义DB发现模块初始化结构体
	  ble_db_discovery_init_t db_init;

    memset(&db_init, 0, sizeof(ble_db_discovery_init_t));

    db_init.evt_handler  = db_disc_handler;
    db_init.p_gatt_queue = &m_ble_gatt_queue;
    //初始化DB发现模块
    ret_code_t err_code = ble_db_discovery_init(&db_init);
    APP_ERROR_CHECK(err_code);
}

//串口打印出从机发过来得数据
static void uart_chars_print(uint8_t * p_data, uint16_t data_len)
{
    ret_code_t ret_val;

    NRF_LOG_DEBUG("Receiving data.");
    NRF_LOG_HEXDUMP_DEBUG(p_data, data_len);

    for (uint32_t i = 0; i < data_len; i++)
    {
        do
        {
            ret_val = app_uart_put(p_data[i]);
            if ((ret_val != NRF_SUCCESS) && (ret_val != NRF_ERROR_BUSY))
            {
                uart_tx_errors++;
                return; /* Receiver can resynchronize on the next framed notification. */
            }
        } while (ret_val == NRF_ERROR_BUSY);
    }
    /* Binary Notify payloads must reach UART byte-for-byte, including CRC. */
}
//串口透传客户端事件处理函数，处理来自于串口透传客户端“ble_uarts_c程序模块”的事件
static void ble_uarts_c_evt_handler(ble_uarts_c_t * p_ble_uarts_c, ble_uarts_c_evt_t const * p_ble_uarts_evt)
{
    ret_code_t err_code;

    switch (p_ble_uarts_evt->evt_type)
    {
        case BLE_UARTS_C_EVT_DISCOVERY_COMPLETE://服务发现完成事件
            NRF_LOG_INFO("Discovery complete.");
				    //分配特征句柄
				    err_code = ble_uarts_c_handles_assign(p_ble_uarts_c, p_ble_uarts_evt->conn_handle, &p_ble_uarts_evt->handles);
            APP_ERROR_CHECK(err_code);
            //使能从机得Notify（通知）
            err_code = ble_uarts_c_tx_notif_enable(p_ble_uarts_c);
            APP_ERROR_CHECK(err_code);
            NRF_LOG_INFO("Connected to device with Nordic UART Service.");
            break;

        case BLE_UARTS_C_EVT_NUS_TX_EVT://数据接收事件，串口打印接收的数据
            uart_chars_print(p_ble_uarts_evt->p_data, p_ble_uarts_evt->data_len);
            break;

        case BLE_UARTS_C_EVT_DISCONNECTED://连接断开，重启扫描
            NRF_LOG_INFO("Disconnected.");
            scan_start();
            break;
    }
}
//串口透传客户端错误处理函数
static void uarts_error_handler(uint32_t nrf_error)
{
    APP_ERROR_HANDLER(nrf_error);
}
//初始化串口透传客户端，将串口透传服务的UUID注册给DB发现模块
static void uarts_c_init(void)
{
	  ret_code_t       err_code;
    ble_uarts_c_init_t init;
    //串口透传客户端事件处理函数
    init.evt_handler   = ble_uarts_c_evt_handler;
    init.error_handler = uarts_error_handler;
    init.p_gatt_queue  = &m_ble_gatt_queue;
    //初始化串口透传客户端
    err_code = ble_uarts_c_init(&m_ble_uarts_c, &init);
    APP_ERROR_CHECK(err_code);
}
//主函数
int main()
{
		
		log_init();//初始化log，因为本例使用串口输出扫描到的设备信息，因此log中不要配置UART为输出终端
		timers_init();	  
		uart_config();//初始化串口
	  leds_init();//初始化指示灯
	  db_discovery_init();//初始化DB发现模块    
    power_management_init();//初始化电源管理
    ble_stack_init();//初始化协议栈
    gatt_init();//初始化GATT
	  uarts_c_init();
    //初始化扫描
    scan_init();

    NRF_LOG_INFO("Scanner started.\r\n");

	  //启动扫描
    scan_start();
	
	  for (;;)
    {
        //处理挂起的LOG和运行电源管理
			  idle_state_handle();
    }
}
