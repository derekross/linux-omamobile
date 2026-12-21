# SPDX-License-Identifier: GPL-2.0
#
# Makefile for the Trustonic Kinibi FF-A MobiCore driver.
#
# The driver is a single module.  Both ffa.o (MC_FFA_FASTCALL) and
# ffa_dummy.o are listed; platform.h enables MC_FFA_FASTCALL only when
# CONFIG_ARM_FFA_TRANSPORT is reachable, and the unused file compiles empty.
# The Xen/VLX front- and back-ends are not enabled by platform.h and their
# sources compile empty as well.

ccflags-y += -DNDEBUG
ccflags-y += -I$(src)
ccflags-y += -Wno-declaration-after-statement

obj-$(CONFIG_KINIBI_MOBICORE) += kinibi-mobicore.o

kinibi-mobicore-y := \
	admin.o \
	client.o \
	clientlib.o \
	clock.o \
	fastcall.o \
	ffa.o \
	ffa_dummy.o \
	iwp.o \
	logging.o \
	main.o \
	mcp.o \
	mmu.o \
	nq.o \
	protocol.o \
	protocol_be.o \
	protocol_fe.o \
	session.o \
	teeclientapi.o \
	user.o \
	vlx_be.o \
	vlx_common.o \
	vlx_fe.o \
	xen_be.o \
	xen_common.o \
	xen_fe.o

ccflags-$(CONFIG_KINIBI_MOBICORE_DEBUG) += -DDEBUG
