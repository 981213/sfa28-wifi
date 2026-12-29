// SPDX-License-Identifier: GPL-2.0-only
#ifndef SFA28_DATAPATH_H
#define SFA28_DATAPATH_H

#include "sfa28_wifi.h"

/* Private lifecycle operations for sfa28_datapath.c. */
int sfa28_napi_init(struct sfa28_dev *sdev);
void sfa28_napi_fini(struct sfa28_dev *sdev);
void sfa28_napi_enable(struct sfa28_dev *sdev);
void sfa28_napi_disable(struct sfa28_dev *sdev);

int sfa28_rx_init(struct sfa28_dev *sdev);
int sfa28_rx_create_pool(struct sfa28_dev *sdev);
int sfa28_rx_start(struct sfa28_dev *sdev);
void sfa28_rx_quiesce(struct sfa28_dev *sdev);
void sfa28_rx_stop(struct sfa28_dev *sdev, bool hw_quiesced);
void sfa28_rx_fini(struct sfa28_dev *sdev);

int sfa28_tx_init(struct sfa28_dev *sdev);
void sfa28_tx_fini_pre_reset(struct sfa28_dev *sdev);
void sfa28_tx_fini_post_reset(struct sfa28_dev *sdev);
int sfa28_tx_start(struct sfa28_dev *sdev);
void sfa28_tx_stop(struct sfa28_dev *sdev, bool hw_quiesced);

#endif
