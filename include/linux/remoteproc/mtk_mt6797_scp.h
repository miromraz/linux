/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6797 SCP vendor-IPI interface.
 *
 * These IDs describe the MT6797 firmware ABI and intentionally differ from the
 * later mtk_scp IPI ABI.  The stock host uses the ready and DVFS messages;
 * other IDs are declared for ABI completeness, not as feature claims.
 */
#ifndef _MTK_MT6797_SCP_H
#define _MTK_MT6797_SCP_H

#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/types.h>

struct mt6797_scp;

typedef void (*mt6797_scp_ipi_handler_t)(void *data, unsigned int len,
					 void *priv);

enum mt6797_scp_ipi_id {
	MT6797_SCP_IPI_WDT = 0,
	MT6797_SCP_IPI_TEST1,
	MT6797_SCP_IPI_TEST2,
	MT6797_SCP_IPI_LOGGER,
	MT6797_SCP_IPI_SWAP,
	MT6797_SCP_IPI_VOW,
	MT6797_SCP_IPI_AUDIO,
	MT6797_SCP_IPI_THERMAL,
	MT6797_SCP_IPI_SPM,
	MT6797_SCP_IPI_DVT_TEST,
	MT6797_SCP_IPI_I2C,
	MT6797_SCP_IPI_TOUCH,
	MT6797_SCP_IPI_SENSOR,
	MT6797_SCP_IPI_TIME_SYNC,
	MT6797_SCP_IPI_GPIO,
	MT6797_SCP_IPI_BUF_FULL,
	MT6797_SCP_IPI_DFS,
	MT6797_SCP_IPI_SHF,
	MT6797_SCP_IPI_CONSYS,
	MT6797_SCP_IPI_OCD,
	MT6797_SCP_IPI_APDMA,
	MT6797_SCP_IPI_IRQ_AST,
	MT6797_SCP_IPI_DFS4MD,
	MT6797_SCP_IPI_SCP_READY,
	MT6797_SCP_IPI_ETM_DUMP,
	MT6797_SCP_IPI_APCCCI,
	MT6797_SCP_IPI_RAM_DUMP,
	MT6797_SCP_IPI_DVFS_DEBUG,
	MT6797_SCP_IPI_DVFS_FIX_OPP_SET,
	MT6797_SCP_IPI_DVFS_FIX_OPP_EN,
	MT6797_SCP_IPI_DVFS_LIMIT_OPP_SET,
	MT6797_SCP_IPI_DVFS_LIMIT_OPP_EN,
	MT6797_SCP_IPI_DVFS_DISABLE,
	MT6797_SCP_IPI_DVFS_SLEEP,
	MT6797_SCP_IPI_DVFS_WAKE,
	MT6797_SCP_IPI_DUMP_REG,
	MT6797_SCP_IPI_SCP_STATE,
	MT6797_SCP_IPI_DVFS_SET_FREQ,
	MT6797_SCP_IPI_CHRE,
	MT6797_SCP_IPI_CHREX,
	MT6797_SCP_IPI_MAX,
};

struct mt6797_scp *mt6797_scp_get(struct platform_device *pdev);
void mt6797_scp_put(struct mt6797_scp *scp);
struct rproc *mt6797_scp_get_rproc(struct mt6797_scp *scp);

int mt6797_scp_ipi_register(struct mt6797_scp *scp, u32 id,
			    mt6797_scp_ipi_handler_t handler, void *priv);
void mt6797_scp_ipi_unregister(struct mt6797_scp *scp, u32 id);

/* wait_ms == 0 means fire-and-forget.  Otherwise wait for the mailbox to be
 * consumed, not for a protocol-specific response IPI.  Callable only from
 * process context.
 */
int mt6797_scp_ipi_send(struct mt6797_scp *scp, u32 id, const void *buf,
			unsigned int len, unsigned int wait_ms);

#endif /* _MTK_MT6797_SCP_H */
