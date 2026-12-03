# SPDX-License-Identifier: GPL-2.0
#
# ubcore provider for the QEMU "ub-sudma" software UDMA device.
# Out of tree: make -C /lib/modules/$(uname -r)/build M=$PWD CONFIG_UB_SUDMA=m
#

obj-$(CONFIG_UB_SUDMA) += sudma.o
sudma-objs := sudma_main.o sudma_verbs.o sudma_dp.o
