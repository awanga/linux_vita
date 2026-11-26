# SPDX-License-Identifier: GPL-2.0
#
# The SGX services driver (DDK 1.17.4948957) for the PlayStation Vita.
#
# The driver is built from sources shared by several SoC variants; the
# variant is chosen by the environment passed to its Makefile (SOC_FAMILY
# selects the system layer, SGX and SGX_REV the core).  The ID registers of
# the console's GPU read core 0x0117, revision 2.1.6 and four cores.
#
# The kernel has no module support, so the driver is linked in: the sub-
# directory is entered as an ordinary obj-y directory.

ifneq ($(CONFIG_SGX_VITA),)
export SOC_VENDOR := sony
export SOC_FAMILY := vita
export SOC := vita
ifeq ($(CONFIG_SGX_VITA_STANDIN_544),y)
export SGX := sgx544
export SGX_FLAG := SGX544
export SGX_REV := 116
else
export SGX := sgx543
export SGX_FLAG := SGX543
export SGX_REV := 216
endif
export AM_VERSION := 0
export TARGET_TYPE := $(CONFIG_SGX_VITA)

obj-$(CONFIG_SGX_VITA) += 1.17.4948957/eurasia_km/
endif
