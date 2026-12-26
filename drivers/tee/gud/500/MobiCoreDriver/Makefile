# SPDX-License-Identifier: GPL-2.0-only
#
# Makefile for the Trustonic Kinibi v500 core driver (mainline Linux 7.3 port)
#
obj-$(CONFIG_TRUSTONIC_TEE_SUPPORT) += mcDrvModule.o

mcDrvModule-y := \
	admin.o \
	client.o \
	clientlib.o \
	clock.o \
	fastcall.o \
	iwp.o \
	logging.o \
	main.o \
	mcp.o \
	mmu.o \
	nq.o \
	protocol.o \
	session.o \
	teeclientapi.o \
	user.o

ccflags-y += -DNDEBUG
ccflags-y += -Wno-declaration-after-statement
ccflags-y += -Wno-missing-prototypes
ccflags-y += -I$(src)
ccflags-$(CONFIG_TRUSTONIC_TEE_DEBUG) += -DDEBUG
