/*************************************************************************/ /*!
@Copyright      Copyright (c) Imagination Technologies Ltd. All Rights Reserved
@License        Dual MIT/GPLv2

The contents of this file are subject to the MIT license as set out below.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

Alternatively, the contents of this file may be used under the terms of
the GNU General Public License Version 2 ("GPL") in which case the provisions
of GPL are applicable instead of those above.

If you wish to allow use of your version of this file only under the terms of
GPL, and not to allow others to use your version of this file under the terms
of the MIT license, indicate your decision by deleting the provisions above
and replace them with the notice and other provisions required by GPL as set
out in the file called "GPL-COPYING" included in this distribution. If you do
not delete the provisions above, a recipient may use your version of this file
under the terms of either the MIT license or GPL.

This License is also included in this distribution in the file called
"MIT-COPYING".

EXCEPT AS OTHERWISE STATED IN A NEGOTIATED AGREEMENT: (A) THE SOFTWARE IS
PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR
PURPOSE AND NONINFRINGEMENT; AND (B) IN NO EVENT SHALL THE AUTHORS OR
COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/ /**************************************************************************/

#include <linux/version.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/hardirq.h>
#include <linux/mutex.h>
#include <linux/slab.h>

#include "sgxdefs.h"
#include "services_headers.h"
#include "sysinfo.h"
#include "sgxapi_km.h"
#include "sysconfig.h"
#include "sgxinfokm.h"
#include "syslocal.h"

#include <linux/moduleparam.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/soc/sony/vita-vid.h>
#include <linux/types.h>

/*
 * The GPU's power is switched through a secure monitor call (see sysconfig.h),
 * which also releases its reset and opens its clock gate.  r2 and r3 come back
 * overwritten by the monitor, which is why they are outputs.
 */
static int VitaSmcGpuPower(unsigned int state)
{
	register unsigned int r0 asm("r0") = SYS_VITA_SMC_DOMAIN_GPU;
	register unsigned int r1 asm("r1") = state;
	register unsigned int r2 asm("r2") = 0;
	register unsigned int r3 asm("r3") = 0;
	register unsigned int r12 asm("r12") = SYS_VITA_SMC_POWER;

	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3)
		     : "r"(r12)
		     : "memory");
	return (int)r0;
}

/* How often the GPU was powered on and off, for judging active power management. */
static unsigned int vita_power_ons, vita_power_offs;
module_param(vita_power_ons, uint, 0444);
module_param(vita_power_offs, uint, 0444);

extern struct platform_device *gpsPVRLDMDev;

static PVRSRV_ERROR PowerLockWrap(SYS_SPECIFIC_DATA *psSysSpecData, IMG_BOOL bTryLock)
{
	if (!in_interrupt())
	{
		if (bTryLock)
		{
			int locked = mutex_trylock(&psSysSpecData->sPowerLock);
			if (locked == 0)
			{
				return PVRSRV_ERROR_RETRY;
			}
		}
		else
		{
			mutex_lock(&psSysSpecData->sPowerLock);
		}
	}

	return PVRSRV_OK;
}

static IMG_VOID PowerLockUnwrap(SYS_SPECIFIC_DATA *psSysSpecData)
{
	if (!in_interrupt())
	{
		mutex_unlock(&psSysSpecData->sPowerLock);
	}
}

PVRSRV_ERROR SysPowerLockWrap(IMG_BOOL bTryLock)
{
	SYS_DATA	*psSysData;

	SysAcquireData(&psSysData);

	return PowerLockWrap(psSysData->pvSysSpecificData, bTryLock);
}

IMG_VOID SysPowerLockUnwrap(IMG_VOID)
{
	SYS_DATA	*psSysData;

	SysAcquireData(&psSysData);

	PowerLockUnwrap(psSysData->pvSysSpecificData);
}

/*
 * This function should be called to unwrap the Services power lock, prior
 * to calling any function that might sleep.
 * This function shouldn't be called prior to calling EnableSystemClocks
 * or DisableSystemClocks, as those functions perform their own power lock
 * unwrapping.
 * If the function returns IMG_TRUE, UnwrapSystemPowerChange must be
 * called to rewrap the power lock, prior to returning to Services.
 */
IMG_BOOL WrapSystemPowerChange(SYS_SPECIFIC_DATA *psSysSpecData)
{
	
	return IMG_TRUE;
}

IMG_VOID UnwrapSystemPowerChange(SYS_SPECIFIC_DATA *psSysSpecData)
{
	
}

/*
 * Return SGX timining information to caller.
 */
IMG_VOID SysGetSGXTimingInformation(SGX_TIMING_INFORMATION *psTimingInfo)
{
#if !defined(NO_HARDWARE)
	PVR_ASSERT(atomic_read(&gpsSysSpecificData->sSGXClocksEnabled) != 0);
#endif
	psTimingInfo->ui32CoreClockSpeed = gpsSysSpecificData->ulGPURate;
	psTimingInfo->ui32HWRecoveryFreq = SYS_SGX_HWRECOVERY_TIMEOUT_FREQ;
	psTimingInfo->ui32uKernelFreq = SYS_SGX_PDS_TIMER_FREQ;
#if defined(SUPPORT_ACTIVE_POWER_MANAGEMENT)
	psTimingInfo->bEnableActivePM = IMG_TRUE;
#else
	psTimingInfo->bEnableActivePM = IMG_FALSE;
#endif /* SUPPORT_ACTIVE_POWER_MANAGEMENT */
	psTimingInfo->ui32ActivePowManLatencyms = SYS_SGX_ACTIVE_POWER_LATENCY_MS;
}

/*
 * The GPU runs at its fastest operating point.  The clock is switched with
 * the GPU powered and idle, as the Vita OS switches it: the first power-on
 * raises VDDG and then the clock through the OPP core; a later one finds the
 * rail already there and puts the clock back if the power cycle lost it.
 */
static int VitaSetGPURate(SYS_SPECIFIC_DATA *psSysSpecData)
{
	struct device *dev = &gpsPVRLDMDev->dev;
	unsigned long rate = psSysSpecData->ulGPURate;
	struct clk *clk = psSysSpecData->psGPUClk;
	int err = 0;

	if (!psSysSpecData->bGPURateSet) {
		err = dev_pm_opp_set_rate(dev, rate);
		if (!err) {
			psSysSpecData->bGPURateSet = IMG_TRUE;
			dev_info(dev, "GPU clock %lu kHz\n", clk_get_rate(clk) / 1000);
		}
	} else if (clk_get_rate(clk) != rate) {
		dev_info(dev, "GPU clock lost across a power cycle; set again\n");
		err = clk_set_rate(clk, rate);
	}
	if (err)
		dev_err(dev, "cannot set the GPU clock to %lu kHz: %d\n", rate / 1000, err);
	return err;
}

/*!
******************************************************************************

 @Function  EnableSGXClocks

 @Description Power the GPU on.  The call also releases the GPU's reset and
              opens its clock gate; the register window answers afterwards
              (master bank only: see docs/vita/linux-boot.md).

 @Return   PVRSRV_ERROR

******************************************************************************/
PVRSRV_ERROR EnableSGXClocks(SYS_DATA *psSysData, IMG_BOOL bNoDev)
{
#if !defined(NO_HARDWARE)
	SYS_SPECIFIC_DATA *psSysSpecData = (SYS_SPECIFIC_DATA *) psSysData->pvSysSpecificData;

	PVR_UNREFERENCED_PARAMETER(bNoDev);

	if (atomic_read(&psSysSpecData->sSGXClocksEnabled) != 0)
	{
		return PVRSRV_OK;
	}

	PVR_DPF((PVR_DBG_MESSAGE, "EnableSGXClocks: powering the GPU on"));
	if (VitaSmcGpuPower(1) != 0)
	{
		PVR_DPF((PVR_DBG_ERROR, "EnableSGXClocks: the power call failed"));
		return PVRSRV_ERROR_UNABLE_TO_ENABLE_CLOCK;
	}
	vita_power_ons++;

	if (VitaSetGPURate(psSysSpecData)) {
		VitaSmcGpuPower(0);
		vita_power_offs++;
		return PVRSRV_ERROR_UNABLE_TO_ENABLE_CLOCK;
	}

	SysEnableSGXInterrupts(psSysData);
	atomic_set(&psSysSpecData->sSGXClocksEnabled, 1);
#else
	PVR_UNREFERENCED_PARAMETER(psSysData);
	PVR_UNREFERENCED_PARAMETER(bNoDev);
#endif
	return PVRSRV_OK;
}

/*!
******************************************************************************

 @Function  DisableSGXClocks

 @Description Power the GPU off.

 @Return   none

******************************************************************************/
IMG_VOID DisableSGXClocks(SYS_DATA *psSysData)
{
#if !defined(NO_HARDWARE)
	SYS_SPECIFIC_DATA *psSysSpecData = (SYS_SPECIFIC_DATA *) psSysData->pvSysSpecificData;

	if (atomic_read(&psSysSpecData->sSGXClocksEnabled) == 0)
	{
		return;
	}

	PVR_DPF((PVR_DBG_MESSAGE, "DisableSGXClocks: powering the GPU off"));
	SysDisableSGXInterrupts(psSysData);
	VitaSmcGpuPower(0);
	vita_power_offs++;
	atomic_set(&psSysSpecData->sSGXClocksEnabled, 0);
#else
	PVR_UNREFERENCED_PARAMETER(psSysData);
#endif
}

/*
 * There are no separate system clocks to set up: the power call above is the
 * whole of it.  Without active power management the GPU is powered with the
 * system clocks (EnableSystemClocksWrap), so it must also go off with them, or
 * a system suspend leaves it powered.
 */
PVRSRV_ERROR EnableSystemClocks(SYS_DATA *psSysData)
{
	SYS_SPECIFIC_DATA *psSysSpecData = (SYS_SPECIFIC_DATA *) psSysData->pvSysSpecificData;

	psSysSpecData->bSysClocksOneTimeInit = IMG_TRUE;
	return PVRSRV_OK;
}

IMG_VOID DisableSystemClocks(SYS_DATA *psSysData)
{
	DisableSGXClocks(psSysData);
}

/* The platform glue enables and disables runtime PM for the device, and it
 * powers nothing here (the secure call does), so these have nothing to add.
 * Enabling it a second time only draws "Unbalanced pm_runtime_enable!". */
PVRSRV_ERROR SysPMRuntimeRegister(void)
{
	return PVRSRV_OK;
}

PVRSRV_ERROR SysPMRuntimeUnregister(void)
{
	return PVRSRV_OK;
}

/*
 * The operating points with the chip's voltages, and the fastest of them, which
 * the first power-on sets (VitaSetGPURate).  Load scaling is not done.
 */
PVRSRV_ERROR SysDvfsInitialize(SYS_SPECIFIC_DATA *psSysSpecificData)
{
	static const char * const supplies[] = { "sgx", NULL };
	struct device *dev = &gpsPVRLDMDev->dev;
	unsigned long rate = ULONG_MAX;
	struct dev_pm_opp *opp;
	int err;

	psSysSpecificData->psGPUClk = devm_clk_get(dev, "core");
	err = PTR_ERR_OR_ZERO(psSysSpecificData->psGPUClk);
	if (!err)
		err = devm_pm_opp_set_regulators(dev, supplies);
	if (!err)
		err = devm_pm_opp_of_add_table(dev);
	if (!err)
		err = vita_vid_opp_set_voltages(dev);
	if (!err) {
		opp = dev_pm_opp_find_freq_floor(dev, &rate);
		err = PTR_ERR_OR_ZERO(opp);
	}
	if (err) {
		dev_err_probe(dev, err, "no GPU clock or operating points\n");
		return PVRSRV_ERROR_INIT_FAILURE;
	}
	dev_pm_opp_put(opp);

	psSysSpecificData->ulGPURate = rate;
	return PVRSRV_OK;
}

PVRSRV_ERROR SysDvfsDeinitialize(SYS_SPECIFIC_DATA *psSysSpecificData)
{
	PVR_UNREFERENCED_PARAMETER(psSysSpecificData);

	return PVRSRV_OK;
}


/* No per-power-state policy: the secure-call power switch is all there is. */
IMG_VOID SysSGXIdleEntered(IMG_VOID)
{
}

IMG_VOID SysSGXCommandPending(IMG_BOOL bSGXIdle)
{
	PVR_UNREFERENCED_PARAMETER(bSGXIdle);
}
