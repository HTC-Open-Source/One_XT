/*
 * arch/arm/mach-tegra/include/mach/io.h
 *
 * Copyright (C) 2010 Google, Inc.
 * Copyright (C) 2011 NVIDIA Corporation.
 *
 * Author:
 *	Colin Cross <ccross@google.com>
 *	Erik Gilling <konkers@google.com>
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#ifndef __MACH_TEGRA_IO_H
#define __MACH_TEGRA_IO_H

#ifdef CONFIG_ARCH_TEGRA_2x_SOC
#define IO_SPACE_LIMIT 0xffff
#else
#define IO_SPACE_LIMIT 0xffffffff
#endif

/* On TEGRA, many peripherals are very closely packed in
 * two 256MB io windows (that actually only use about 64KB
 * at the start of each).
 *
 * We will just map the first 1MB of each window (to minimize
 * pt entries needed) and provide a macro to transform physical
 * io addresses to an appropriate void __iomem *.
 *
 */

#define IO_IRAM_PHYS	0x40000000
#define IO_IRAM_VIRT	0xFE400000
#define IO_IRAM_SIZE	SZ_256K

#define IO_CPU_PHYS	0x50000000
#define IO_CPU_VIRT	0xFE000000
#define IO_CPU_SIZE	SZ_1M

#define IO_PPSB_PHYS	0x60000000
#define IO_PPSB_VIRT	0xFE200000
#define IO_PPSB_SIZE	SZ_1M

#define IO_APB_PHYS	0x70000000
#define IO_APB_VIRT	0xFE300000
#define IO_APB_SIZE	SZ_1M

#ifdef CONFIG_ARCH_TEGRA_2x_SOC
#define IO_USB_PHYS	0xC5000000
#else
#define IO_USB_PHYS	0x7D000000
#endif
#define IO_USB_VIRT	0xFE500000
#define IO_USB_SIZE	SZ_1M

#ifdef CONFIG_ARCH_TEGRA_2x_SOC
#define IO_SDMMC_PHYS	0xC8000000
#else
#define IO_SDMMC_PHYS	0x78000000
#endif
#define IO_SDMMC_VIRT	0xFE600000
#define IO_SDMMC_SIZE	SZ_1M

#define IO_HOST1X_PHYS	0x54000000
#define IO_HOST1X_VIRT	0xFE700000
#define IO_HOST1X_SIZE	SZ_4M

#define IO_PPCS_PHYS   0x7C000000
#define IO_PPCS_VIRT   0xFE100000
#define IO_PPCS_SIZE   SZ_1M

#define IO_TO_VIRT_BETWEEN(p, st, sz)	((p) >= (st) && (p) < ((st) + (sz)))
#define IO_TO_VIRT_XLATE(p, pst, vst)	(((p) - (pst) + (vst)))

#define IO_TO_VIRT(n) ( \
	IO_TO_VIRT_BETWEEN((n), IO_PPSB_PHYS, IO_PPSB_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_PPSB_PHYS, IO_PPSB_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_APB_PHYS, IO_APB_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_APB_PHYS, IO_APB_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_CPU_PHYS, IO_CPU_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_CPU_PHYS, IO_CPU_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_IRAM_PHYS, IO_IRAM_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_IRAM_PHYS, IO_IRAM_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_HOST1X_PHYS, IO_HOST1X_SIZE) ?	\
		IO_TO_VIRT_XLATE((n), IO_HOST1X_PHYS, IO_HOST1X_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_USB_PHYS, IO_USB_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_USB_PHYS, IO_USB_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_SDMMC_PHYS, IO_SDMMC_SIZE) ?		\
		IO_TO_VIRT_XLATE((n), IO_SDMMC_PHYS, IO_SDMMC_VIRT) :	\
	IO_TO_VIRT_BETWEEN((n), IO_PPCS_PHYS, IO_PPCS_SIZE) ?		\
	IO_TO_VIRT_XLATE((n), IO_PPCS_PHYS, IO_PPCS_VIRT) :		\
	0)

#ifndef __ASSEMBLER__

#if defined(CONFIG_MEMORY_FOOTPRINT_DEBUGGING)
extern int mf_done;

#define MF_START_DEBUG_TAG_SIZE	8
#define NV_CPU_HOTPLUG_DEBUG_TAG_SIZE	12
#define NV_CPU_HOTPLUG_DEBUG_BLOCK_SIZE	20
#define MP_CPU_HOTPLUG_DEBUG_TAG_SIZE	12
#define MP_CPU_HOTPLUG_DEBUG_BLOCK_SIZE	140
#define CPU_IDLE_DEBUG_TAG_SIZE		4
#define CPU_IDLE_DEBUG_BLOCK_SIZE	8

#define MF_DEBUG(set, offset, debug_flag)	MF_SET_##set(offset, debug_flag)
#define MF_SET_1(offset, debug_flag)	do { if(likely(mf_done)) mf->nv_hotplug_block[offset] = debug_flag; } while (0)
#define MF_SET_3(offset, debug_flag)	do { if(likely(mf_done)) mf->mp_hotplug_block[offset] = debug_flag; } while (0)
#define MF_SET_4(offset, debug_flag)	do { if(likely(mf_done)) mf->idle0_block[offset] = debug_flag; } while (0)
#define MF_SET_5(offset, debug_flag)	do { if(likely(mf_done)) mf->idle1_block[offset] = debug_flag; } while (0)
#define MF_SET_6(offset, debug_flag)	do { if(likely(mf_done)) mf->idle2_block[offset] = debug_flag; } while (0)
#define MF_SET_7(offset, debug_flag)	do { if(likely(mf_done)) mf->idle3_block[offset] = debug_flag; } while (0)
#define MF_DEBUG_CPUs_IDLE(set, offset, debug_flag)	do { if(set == 0) MF_SET_4(offset, debug_flag);	\
		else if(set == 1) MF_SET_5(offset, debug_flag);	\
		else if(set == 2) MF_SET_6(offset, debug_flag);	\
		else if(set == 3) MF_SET_7(offset, debug_flag);	\
		} while (0)

struct memory_footptint
{
	char mf_start_tag[MF_START_DEBUG_TAG_SIZE];
	char nv_hotplug_tag[NV_CPU_HOTPLUG_DEBUG_TAG_SIZE];
	char nv_hotplug_block[NV_CPU_HOTPLUG_DEBUG_BLOCK_SIZE];
	char mp_hotplug_tag[MP_CPU_HOTPLUG_DEBUG_TAG_SIZE];
	char mp_hotplug_block[MP_CPU_HOTPLUG_DEBUG_BLOCK_SIZE];
	char idle0_tag[CPU_IDLE_DEBUG_TAG_SIZE];
	char idle0_block[CPU_IDLE_DEBUG_BLOCK_SIZE];
	char idle1_tag[CPU_IDLE_DEBUG_TAG_SIZE];
	char idle1_block[CPU_IDLE_DEBUG_BLOCK_SIZE];
	char idle2_tag[CPU_IDLE_DEBUG_TAG_SIZE];
	char idle2_block[CPU_IDLE_DEBUG_BLOCK_SIZE];
	char idle3_tag[CPU_IDLE_DEBUG_TAG_SIZE];
	char idle3_block[CPU_IDLE_DEBUG_BLOCK_SIZE];
};
#else
#define MF_DEBUG(set, offset, debug_flag)
#define MF_DEBUG_CPUs_IDLE(set, offset, debug_flag)
#endif

#define __arch_ioremap		tegra_ioremap
#define __arch_iounmap		tegra_iounmap

void __iomem *tegra_ioremap(unsigned long phys, size_t size, unsigned int type);
void tegra_iounmap(volatile void __iomem *addr);

#define IO_ADDRESS(n) ((void __iomem *) IO_TO_VIRT(n))

#if (defined(CONFIG_TEGRA_PCI) && defined(CONFIG_ARCH_TEGRA_2x_SOC))
extern void __iomem *tegra_pcie_io_base;

static inline void __iomem *__io(unsigned long addr)
{
	return tegra_pcie_io_base + (addr & IO_SPACE_LIMIT);
}
#else
static inline void __iomem *__io(unsigned long addr)
{
	return (void __iomem *)addr;
}
#endif

#define __io(a)         __io(a)
#define __mem_pci(a)    (a)

#endif

#endif
