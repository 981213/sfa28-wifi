/*
 * =====================================================================================
 *
 *       Filename:  rf_pl_ref.h
 *
 *    Description:  all statement reference with the platform are defined here
 *        Version:  1.0
 *        Created:  12/30/2016 02:34:36 PM
 *       Revision:  none
 *       Compiler:  gcc
 *
 *        Company:  Siflower Communication Tenology Co.,Ltd
 *
 * =====================================================================================
 */


#ifndef _RF_PL_REF_H_
#define _RF_PL_REF_H_

#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>

#include "sf_wifi_rf.h"

#define DEFAULT_LPCLK_GPIONUM           24


#define CLIENT_LB 1
#define CLIENT_HB 2

#define SUPPORT_MAX_CLIENT_NUM SF_WIFI_RF_NUM_BANDS

#ifdef CONFIG_SFA28_FULLMASK
//config of external pa
struct rf_ex_pa_config {
    uint8_t lb1_idle_cfg;
    uint8_t lb1_rx_cfg;
    uint8_t lb1_tx_cfg;
    uint8_t lb1_pa_cfg;
    uint8_t lb2_idle_cfg;
    uint8_t lb2_rx_cfg;
    uint8_t lb2_tx_cfg;
    uint8_t lb2_pa_cfg;
    uint8_t hb1_idle_cfg;
    uint8_t hb1_rx_cfg;
    uint8_t hb1_tx_cfg;
    uint8_t hb1_pa_cfg;
    uint8_t hb2_idle_cfg;
    uint8_t hb2_rx_cfg;
    uint8_t hb2_tx_cfg;
    uint8_t hb2_pa_cfg;
    uint8_t hb_rx_step2_value;
    uint8_t hb_rx_step2_delay;
    uint8_t hb_tx_step2_delay;
};
#endif

struct sfax8_rf_thermal_state {
    unsigned long state;
    int temp;
    int temp_last;
    int relative_diff;
    unsigned int count;
};

struct rf_client_info {
    int8_t band_type;
    sf_wifi_rf_callback_t cb;
    void *cb_data;
};

struct sf_wifi_rf_phy {
    struct phy *phy;
    struct rf_pl_context *rf;
    int8_t band_type;
};

//CATENA RF PRIVATE PLATFORM DRIVER DATA
struct rf_pl_context{
    //indicated if the fw has been loaded
    int8_t fw_loaded;
    //indicated if the rf pmem has successfully booted up
    int8_t booted;
    //indicated if low baseband is working
    int8_t lb_working;
    //indicated if high baseband is working
    int8_t hb_working;
    //indicated if a calibrating is going on, can not do the normal job when we are calibrating
    int8_t calibrating;
    bool cali_restore_pending;
    bool ate_active;
    //this is used for read rf hw version
    int rf_hw_version;

    //how many rf_irq has been generated, this is used for statistics
    uint32_t irq_num;

    //interface between bb & rf
    struct mutex bb_mtx;
    spinlock_t cali_lock;
    struct delayed_work cali_work;
    struct rf_client_info clients[SUPPORT_MAX_CLIENT_NUM];
    struct sf_wifi_rf_phy phys[SUPPORT_MAX_CLIENT_NUM];
    struct rf_cmd_dump_set rf_cmd_sets[SUPPORT_MAX_CLIENT_NUM];

    //the debug fs root node
    struct dentry *debugfs;
    uint16_t dbg_reg_addr;
    uint32_t dbg_recalibrate;

    //get from system resource
    void __iomem *base;
    void __iomem *memory_control;
    void __iomem *system_reset;
    struct reset_control *reset;
    struct clk *bus_clk;
    struct clk_bulk_data *clks;
    int num_clks;
    int irq;
    unsigned long irq_source;
    //HK IRQ num
    uint32_t hk_irq_source_num[16];
    //Command Error IRQ num
    uint32_t cmd_err_irq_source_num[16];
    long long cali_work_num;
    uint8_t enable_recali;

    //XO config value
    uint16_t xo_config;

    //trx chain enable or disable
    //bit0 -7
    //lb1_rx lb1_tx lb2_rx lb2_tx hb1_rx hb1_tx hb2_rx hb2_tx
    //0 means off, 1 means on
    uint8_t trx_path_cfg;

    //external pa
    bool lb_ex_pa_exist;
    bool hb_ex_pa_exist;
    struct rf_ex_pa_config ex_pa_config;

#ifdef CFG_DUAL_ANTENNA_CALIBRATE
	unsigned int dual_antenna_calibrate;
#endif
    //colling temperature state
    struct sfax8_rf_thermal_state rf_thermal_state;
    struct rf_cooling_temp_set cooling_temp_set;

    struct timer_list lp_clk_timer;
    bool lp_clk_timer_enable;
    bool lp_clk_timer_gpio;
    int lp_clk_timer_gpio_num;
    uint8_t lp_clk_edge;
    uint8_t hk_time_source;
    int32_t hk_temp_diff;

    //rf gain table
    bool update_tx_gain_table;
    struct device *dev;

    //rf_firmware_version
    uint32_t rf_sw_version;
    uint32_t rf_sw_version1;
    uint32_t cali_table_version;
};

int call_umhelper(char *cmd, char *args);
void sf_wifi_rf_force_calibrate(uint32_t type);

#endif
