# SPDX-License-Identifier: GPL-2.0-only
#
# Makefile for the NXP SNxxx NFC driver
#

ccflags-y += -I$(srctree)/$(src)/include

obj-$(CONFIG_NXP_NFC_I2C) += nxp-nci-sn.o

nxp-nci-sn-objs := nfc/ese_cold_reset.o \
		   nfc/common.o \
		   nfc/common_nxp.o \
		   nfc/common_qcom.o \
		   nfc/i2c_drv.o
