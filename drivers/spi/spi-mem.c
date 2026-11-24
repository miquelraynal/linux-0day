// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 Exceet Electronics GmbH
 * Copyright (C) 2018 Bootlin
 *
 * Author: Boris Brezillon <boris.brezillon@bootlin.com>
 */
#include <linux/dmaengine.h>
#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>
#include <linux/sched/task_stack.h>

#define CREATE_TRACE_POINTS
#include <trace/events/spi-mem.h>

#include "internals.h"

#define SPI_MEM_MAX_BUSWIDTH		8

/**
 * spi_controller_dma_map_mem_op_data() - DMA-map the buffer attached to a
 *					  memory operation
 * @ctlr: the SPI controller requesting this dma_map()
 * @op: the memory operation containing the buffer to map
 * @sgt: a pointer to a non-initialized sg_table that will be filled by this
 *	 function
 *
 * Some controllers might want to do DMA on the data buffer embedded in @op.
 * This helper prepares everything for you and provides a ready-to-use
 * sg_table. This function is not intended to be called from spi drivers.
 * Only SPI controller drivers should use it.
 * Note that the caller must ensure the memory region pointed by
 * op->data.buf.{in,out} is DMA-able before calling this function.
 *
 * Return: 0 in case of success, a negative error code otherwise.
 */
int spi_controller_dma_map_mem_op_data(struct spi_controller *ctlr,
				       const struct spi_mem_op *op,
				       struct sg_table *sgt)
{
	struct device *dmadev;

	if (!op->data.nbytes)
		return -EINVAL;

	if (op->data.dir == SPI_MEM_DATA_OUT && ctlr->dma_tx)
		dmadev = dmaengine_get_dma_device(ctlr->dma_tx);
	else if (op->data.dir == SPI_MEM_DATA_IN && ctlr->dma_rx)
		dmadev = dmaengine_get_dma_device(ctlr->dma_rx);
	else
		dmadev = ctlr->dev.parent;

	if (!dmadev)
		return -EINVAL;

	return spi_map_buf(ctlr, dmadev, sgt, op->data.buf.in, op->data.nbytes,
			   op->data.dir == SPI_MEM_DATA_IN ?
			   DMA_FROM_DEVICE : DMA_TO_DEVICE);
}
EXPORT_SYMBOL_GPL(spi_controller_dma_map_mem_op_data);

/**
 * spi_controller_dma_unmap_mem_op_data() - DMA-unmap the buffer attached to a
 *					    memory operation
 * @ctlr: the SPI controller requesting this dma_unmap()
 * @op: the memory operation containing the buffer to unmap
 * @sgt: a pointer to an sg_table previously initialized by
 *	 spi_controller_dma_map_mem_op_data()
 *
 * Some controllers might want to do DMA on the data buffer embedded in @op.
 * This helper prepares things so that the CPU can access the
 * op->data.buf.{in,out} buffer again.
 *
 * This function is not intended to be called from SPI drivers. Only SPI
 * controller drivers should use it.
 *
 * This function should be called after the DMA operation has finished and is
 * only valid if the previous spi_controller_dma_map_mem_op_data() call
 * returned 0.
 *
 * Return: 0 in case of success, a negative error code otherwise.
 */
void spi_controller_dma_unmap_mem_op_data(struct spi_controller *ctlr,
					  const struct spi_mem_op *op,
					  struct sg_table *sgt)
{
	struct device *dmadev;

	if (!op->data.nbytes)
		return;

	if (op->data.dir == SPI_MEM_DATA_OUT && ctlr->dma_tx)
		dmadev = dmaengine_get_dma_device(ctlr->dma_tx);
	else if (op->data.dir == SPI_MEM_DATA_IN && ctlr->dma_rx)
		dmadev = dmaengine_get_dma_device(ctlr->dma_rx);
	else
		dmadev = ctlr->dev.parent;

	spi_unmap_buf(ctlr, dmadev, sgt,
		      op->data.dir == SPI_MEM_DATA_IN ?
		      DMA_FROM_DEVICE : DMA_TO_DEVICE);
}
EXPORT_SYMBOL_GPL(spi_controller_dma_unmap_mem_op_data);

static bool spi_mem_op_has_dummy(const struct spi_mem_op *op)
{
	return op->dummy.nbytes || op->dummy.ncycles;
}

/**
 * spi_mem_op_is_dtr() - Is there at least one DTR phase in this op?
 * @op: the SPI memory operation
 *
 * Return: true if there is at least one DTR phase, false otherwise
 */
bool spi_mem_op_is_dtr(const struct spi_mem_op *op)
{
	return op->cmd.dtr || op->addr.dtr || op->data.dtr;
}
EXPORT_SYMBOL_GPL(spi_mem_op_is_dtr);

/**
 * spi_mem_op_is_full_dtr() - Are all phases DTR?
 * @op: the SPI memory operation
 *
 * Return: true if all phases are DTR, false otherwise
 */
bool spi_mem_op_is_full_dtr(const struct spi_mem_op *op)
{
	return op->cmd.dtr &&
	       (!op->addr.nbytes || op->addr.dtr) &&
	       (!op->data.nbytes || op->data.dtr);
}
EXPORT_SYMBOL_GPL(spi_mem_op_is_full_dtr);

/**
 * spi_mem_op_is_full_str() - Are all phases STR?
 * @op: the SPI memory operation
 *
 * Return: true if none of the phases is DTR, false otherwise
 */
bool spi_mem_op_is_full_str(const struct spi_mem_op *op)
{
	return !spi_mem_op_is_dtr(op);
}
EXPORT_SYMBOL_GPL(spi_mem_op_is_full_str);

/**
 * spi_mem_op_uses_mixed_dtr() - Does the DTR parameter change across phases?
 * @op: the SPI memory operation
 *
 * Return: true if at least one but not all phases is DTR, false otherwise
 */
bool spi_mem_op_uses_mixed_dtr(const struct spi_mem_op *op)
{
	return !spi_mem_op_is_full_dtr(op) && !spi_mem_op_is_full_str(op);
}
EXPORT_SYMBOL_GPL(spi_mem_op_uses_mixed_dtr);

/**
 * spi_mem_compat_dummy_buswidth() - Select a bus width for dummy serialization
 * @op: the SPI memory operation
 *
 * Some controllers do manipulate dummy bytes instead of dummy cycles. Dummy
 * phases in those cases require a pseudo bus width and since there should be
 * (in theory) no extra line driven during the dummy phase, the safe assumption
 * in this case is to select the precedent bus width in the operation.
 *
 * Constrained controllers using the data bus width for the dummy phase should
 * not use this helper.
 *
 * Return: the bus width of the address phase if any, or
 *	   the bus width of the command phase otherwise.
 */
u8 spi_mem_compat_dummy_buswidth(const struct spi_mem_op *op)
{
	return op->addr.nbytes ? op->addr.buswidth : op->cmd.buswidth;
}
EXPORT_SYMBOL_GPL(spi_mem_compat_dummy_buswidth);

/**
 * spi_mem_compat_dummy_dtr() - Select a bus DTR state for dummy serialization
 * @op: the SPI memory operation
 *
 * Some controllers do manipulate dummy bytes instead of dummy cycles. Dummy
 * phases in those cases require a pseudo bus DTR state. A safe assumption
 * in this case is to follow the bus width logic, by selecting the precedent bus
 * DTR state in the operation.
 *
 * Constrained controllers using the data bus width for the dummy phase should
 * not use this helper.
 *
 * Return: the bus DTR state of the address phase if any, or
 *	   the bus DTR state of the command phase otherwise.
 */
bool spi_mem_compat_dummy_dtr(const struct spi_mem_op *op)
{
	return op->addr.nbytes ? op->addr.dtr : op->cmd.dtr;
}
EXPORT_SYMBOL_GPL(spi_mem_compat_dummy_dtr);

/**
 * spi_mem_dummy_cycles_to_bytes() - Convert dummy cycles into a number of bytes
 * @op: the SPI memory operation
 * @buswidth: number of IO lanes the controller uses for the dummy phase
 * @dtr: whether the dummy phase is clocked in DTR mode
 *
 * Controllers that can only insert a whole number of dummy bytes must choose
 * a bus width (and DTR) that allows the dummy cycle count to be represented
 * exactly.
 *
 * Return: the number of dummy bytes, or a negative error code if the cycle
 *	   count cannot be represented exactly.
 */
static int spi_mem_dummy_cycles_to_bytes(const struct spi_mem_op *op,
					 u8 buswidth, bool dtr)
{
	u32 bits;

	if (!op->dummy.ncycles)
		return 0;

	if (!buswidth)
		return -EOPNOTSUPP;

	bits = (u32)op->dummy.ncycles * buswidth;
	if (dtr)
		bits *= 2;

	if (bits % 8)
		return -EOPNOTSUPP;

	return bits / 8;
}

/**
 * spi_mem_compat_dummy_bytes() - Convert dummy cycles into a number of bytes
 *				  using the address or command phase
 * @op: the SPI memory operation
 *
 * Controllers that can only insert a whole number of dummy bytes by deriving a
 * pseudo number of dummy bytes to send by reusing the bus configuration of the
 * address phase (or the command phase, if there is no address cycle) may use
 * this helper to perform the calculation.
 *
 * Callers must check for a negative return in ->supports_op() and in
 * ->adjust_op_size() when the conversion is used there. Once the operation has
 * been accepted, ->exec_op() does not need to check the conversion again.
 *
 * Return: the number of dummy bytes, or a negative error code if the cycle
 *	   count cannot be represented exactly.
 */
int spi_mem_compat_dummy_nbytes(const struct spi_mem_op *op)
{
	return spi_mem_dummy_cycles_to_bytes(op, spi_mem_compat_dummy_buswidth(op),
					     spi_mem_compat_dummy_dtr(op));
}
EXPORT_SYMBOL_GPL(spi_mem_compat_dummy_nbytes);

/*
 * Transitional: convert dummy bytes to cycles while legacy @dummy.nbytes
 * producers remain.
 *
 * Return: the number of dummy clock cycles on success, a negative error code
 *	   if the dummy phase cannot be represented as a whole number of clock
 *	   cycles.
 */
static int spi_mem_dummy_bytes_to_cycles(const struct spi_mem_op *op)
{
	u32 bits, bits_per_cycle;

	if (!op->dummy.nbytes)
		return op->dummy.ncycles;

	bits_per_cycle = op->dummy.buswidth;
	if (op->dummy.dtr)
		bits_per_cycle *= 2;
	if (!bits_per_cycle)
		return -EOPNOTSUPP;

	bits = (u32)op->dummy.nbytes * 8;
	if (bits % bits_per_cycle)
		return -EOPNOTSUPP;

	bits /= bits_per_cycle;
	if (bits > U8_MAX)
		return -EOPNOTSUPP;

	return bits;
}

/*
 * Transitional: controllers either program the dummy phase in clock cycles
 * or in whole bytes. Convert the representation used by the operation to the
 * one the controller expects.
 *
 * Return: 0 if the operation is lossless, -EOPNOTSUPP otherwise.
 */
static int spi_mem_convert_dummy(struct spi_mem *mem, struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;
	int n;

	if (!spi_mem_op_has_dummy(op))
		return 0;

	if (op->dummy.ncycles) {
		if (spi_mem_controller_is_capable(ctlr, dummy_cycles))
			return 0;

		n = spi_mem_compat_dummy_nbytes(op);
		if (n < 0 || n > U8_MAX)
			return -EOPNOTSUPP;

		op->dummy.nbytes = n;
		op->dummy.buswidth = spi_mem_compat_dummy_buswidth(op);
		op->dummy.dtr = spi_mem_compat_dummy_dtr(op);
		op->dummy.ncycles = 0;
	} else if (op->dummy.nbytes) {
		if (!spi_mem_controller_is_capable(ctlr, dummy_cycles))
			return 0;

		n = spi_mem_dummy_bytes_to_cycles(op);
		if (n < 0)
			return n;

		op->dummy.ncycles = n;
		op->dummy.nbytes = 0;
	}

	return 0;
}

/**
 * spi_mem_compat_data_dummy_bytes() - Convert dummy cycles into a number of bytes
 *				       using the data phase
 * @op: the SPI memory operation
 *
 * Controllers that can only insert a whole number of dummy bytes by deriving a
 * pseudo number of dummy bytes to send by reusing the bus configuration of the
 * data phase may use this helper to perform the calculation.
 *
 * Callers must check for a negative return in ->supports_op() and in
 * ->adjust_op_size() when the conversion is used there. Once the operation has
 * been accepted, ->exec_op() does not need to check the conversion again.
 *
 * Return: the number of dummy bytes, or a negative error code if the cycle
 *	   count cannot be represented exactly.
 */
int spi_mem_compat_data_dummy_nbytes(const struct spi_mem_op *op)
{
	if (!op->data.nbytes)
		return -EOPNOTSUPP;

	return spi_mem_dummy_cycles_to_bytes(op, op->data.buswidth, op->data.dtr);
}
EXPORT_SYMBOL_GPL(spi_mem_compat_data_dummy_nbytes);

static int spi_check_buswidth_req(struct spi_mem *mem, u8 buswidth, bool tx)
{
	u32 mode = mem->spi->mode;

	switch (buswidth) {
	case 1:
		return 0;

	case 2:
		if ((tx &&
		     (mode & (SPI_TX_DUAL | SPI_TX_QUAD | SPI_TX_OCTAL))) ||
		    (!tx &&
		     (mode & (SPI_RX_DUAL | SPI_RX_QUAD | SPI_RX_OCTAL))))
			return 0;

		break;

	case 4:
		if ((tx && (mode & (SPI_TX_QUAD | SPI_TX_OCTAL))) ||
		    (!tx && (mode & (SPI_RX_QUAD | SPI_RX_OCTAL))))
			return 0;

		break;

	case 8:
		if ((tx && (mode & SPI_TX_OCTAL)) ||
		    (!tx && (mode & SPI_RX_OCTAL)))
			return 0;

		break;

	default:
		break;
	}

	return -ENOTSUPP;
}

static bool spi_mem_check_buswidth(struct spi_mem *mem,
				   const struct spi_mem_op *op)
{
	if (spi_check_buswidth_req(mem, op->cmd.buswidth, true))
		return false;

	if (op->addr.nbytes &&
	    spi_check_buswidth_req(mem, op->addr.buswidth, true))
		return false;

	/*
	 * The dummy phase implies no actual transmission nor reception.
	 * Its buswidth therefore does not matter much.
	 */

	if (op->data.dir != SPI_MEM_NO_DATA &&
	    spi_check_buswidth_req(mem, op->data.buswidth,
				   op->data.dir == SPI_MEM_DATA_OUT))
		return false;

	return true;
}

bool spi_mem_default_supports_op(struct spi_mem *mem,
				 const struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;
	bool op_is_dtr =
		op->cmd.dtr || op->addr.dtr || op->dummy.dtr || op->data.dtr;
	bool op_is_odtr = op->cmd.dtr && op->cmd.buswidth == 8;

	if (op_is_dtr) {
		if (!spi_mem_controller_is_capable(ctlr, dtr) && !ctlr->dtr_caps)
			return false;

		if (op->data.swap16 && !spi_mem_controller_is_capable(ctlr, swap16))
			return false;
	}

	/* Command phase is single byte, except in ODTR mode where it is two */
	if ((!op_is_odtr && op->cmd.nbytes != 1) ||
	    (op_is_odtr && op->cmd.nbytes != 2))
		return false;

	/* ODTR phases shall carry even byte numbers */
	if ((op->addr.dtr && op->addr.buswidth == 8 && op->addr.nbytes % 2) ||
	    (op->dummy.dtr && op->dummy.buswidth == 8 && op->dummy.nbytes % 2) ||
	    (op->data.dtr && op->data.buswidth == 8 && op->data.nbytes % 2)) {
		dev_err(&ctlr->dev,
			"Odd byte numbers not allowed in octal DTR phases\n");
		return false;
	}

	/* DTR to non-DTR transitions are not allowed */
	if (op->cmd.dtr) {
		if ((op->addr.nbytes && !op->addr.dtr) ||
		    (op->dummy.nbytes && !op->dummy.dtr) ||
		    (op->data.nbytes && !op->data.dtr))
			return false;
	}

	if (op->addr.nbytes && op->addr.dtr) {
		if ((op->dummy.nbytes && !op->dummy.dtr) ||
		    (op->data.nbytes && !op->data.dtr))
			return false;
	}

	if (op->dummy.nbytes && op->dummy.dtr) {
		if (op->data.nbytes && !op->data.dtr)
			return false;
	}

	/* Bus width can only grow across phases, ie. 1-4-1, or 1-8-4 are not allowed */
	if ((op->addr.nbytes && op->addr.buswidth < op->cmd.buswidth) ||
	    (op->dummy.nbytes && op->dummy.buswidth < op->cmd.buswidth) ||
	    (op->data.nbytes && op->data.buswidth < op->cmd.buswidth) ||
	    (op->addr.nbytes && op->dummy.nbytes &&
	     op->dummy.buswidth < op->addr.buswidth) ||
	    (op->addr.nbytes && op->data.nbytes && op->data.buswidth < op->addr.buswidth) ||
	    (op->dummy.nbytes && op->data.nbytes && op->data.buswidth < op->dummy.buswidth))
		return false;

	if (op->data.ecc) {
		if (!spi_mem_controller_is_capable(ctlr, ecc))
			return false;
	}

	if (op->max_freq && mem->spi->controller->min_speed_hz &&
	    op->max_freq < mem->spi->controller->min_speed_hz)
		return false;

	if (op->max_freq &&
	    op->max_freq < mem->spi->max_speed_hz) {
		if (!spi_mem_controller_is_capable(ctlr, per_op_freq))
			return false;
	}

	return spi_mem_check_buswidth(mem, op);
}
EXPORT_SYMBOL_GPL(spi_mem_default_supports_op);

static bool spi_mem_buswidth_is_valid(u8 buswidth)
{
	if (hweight8(buswidth) > 1 || buswidth > SPI_MEM_MAX_BUSWIDTH)
		return false;

	return true;
}

static int spi_mem_check_op(const struct spi_mem_op *op)
{
	if (!op->cmd.buswidth || !op->cmd.nbytes)
		return -EINVAL;

	if ((op->addr.nbytes && !op->addr.buswidth) ||
	    (op->dummy.nbytes && !op->dummy.buswidth) ||
	    (op->data.nbytes && !op->data.buswidth))
		return -EINVAL;

	if (op->dummy.nbytes && op->dummy.ncycles)
		return -EINVAL;

	if (op->dummy.nmodecycles && !op->addr.nbytes)
		return -EINVAL;

	if (!spi_mem_buswidth_is_valid(op->cmd.buswidth) ||
	    !spi_mem_buswidth_is_valid(op->addr.buswidth) ||
	    (op->dummy.buswidth &&
	     !spi_mem_buswidth_is_valid(op->dummy.buswidth)) ||
	    !spi_mem_buswidth_is_valid(op->data.buswidth))
		return -EINVAL;

	/* Buffers must be DMA-able. */
	if (WARN_ON_ONCE(op->data.dir == SPI_MEM_DATA_IN &&
			 object_is_on_stack(op->data.buf.in)))
		return -EINVAL;

	if (WARN_ON_ONCE(op->data.dir == SPI_MEM_DATA_OUT &&
			 object_is_on_stack(op->data.buf.out)))
		return -EINVAL;

	return 0;
}

/**
 * spi_mem_supports_mode_cycles() - Check for native mode-cycle support
 * @mem: the SPI memory
 *
 * Return: true if native memory operations can drive the mode bits separately.
 */
bool spi_mem_supports_mode_cycles(struct spi_mem *mem)
{
	struct spi_controller *ctlr = mem->spi->controller;

	return spi_mem_controller_is_capable(ctlr, mode_cycles) &&
	       ctlr->mem_ops && ctlr->mem_ops->exec_op &&
	       !spi_get_csgpiod(mem->spi, 0);
}
EXPORT_SYMBOL_GPL(spi_mem_supports_mode_cycles);

static bool spi_mem_internal_supports_op(struct spi_mem *mem,
					 const struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;

	if (op->dummy.nmodecycles && !spi_mem_supports_mode_cycles(mem))
		return false;

	if (ctlr->mem_ops && ctlr->mem_ops->supports_op)
		return ctlr->mem_ops->supports_op(mem, op);

	return spi_mem_default_supports_op(mem, op);
}

/**
 * spi_mem_supports_op() - Check if a memory device and the controller it is
 *			   connected to support a specific memory operation
 * @mem: the SPI memory
 * @op: the memory operation to check
 *
 * Some controllers are only supporting Single or Dual IOs, others might only
 * support specific opcodes, or it can even be that the controller and device
 * both support Quad IOs but the hardware prevents you from using it because
 * only 2 IO lines are connected.
 *
 * This function checks whether a specific operation is supported.
 *
 * Return: true if @op is supported, false otherwise.
 */
bool spi_mem_supports_op(struct spi_mem *mem, const struct spi_mem_op *op)
{
	struct spi_mem_op eval_op = *op;

	/*
	 * Work on a local copy; this is a pure capability check and must
	 * not modify the caller's op. Stored templates with max_freq == 0
	 * must remain unset so their frequency is always re-capped to the
	 * current device maximum at execution time.
	 */
	spi_mem_adjust_op_freq(mem, &eval_op);

	if (spi_mem_check_op(&eval_op))
		return false;

	if (spi_mem_convert_dummy(mem, &eval_op))
		return false;

	return spi_mem_internal_supports_op(mem, &eval_op);
}
EXPORT_SYMBOL_GPL(spi_mem_supports_op);

static int spi_mem_access_start(struct spi_mem *mem)
{
	struct spi_controller *ctlr = mem->spi->controller;

	/*
	 * Flush the message queue before executing our SPI memory
	 * operation to prevent preemption of regular SPI transfers.
	 */
	spi_flush_queue(ctlr);

	if (ctlr->auto_runtime_pm) {
		int ret;

		ret = pm_runtime_resume_and_get(ctlr->dev.parent);
		if (ret < 0) {
			dev_err(&ctlr->dev, "Failed to power device: %d\n",
				ret);
			return ret;
		}
	}

	mutex_lock(&ctlr->bus_lock_mutex);
	mutex_lock(&ctlr->io_mutex);

	return 0;
}

static void spi_mem_access_end(struct spi_mem *mem)
{
	struct spi_controller *ctlr = mem->spi->controller;

	mutex_unlock(&ctlr->io_mutex);
	mutex_unlock(&ctlr->bus_lock_mutex);

	if (ctlr->auto_runtime_pm)
		pm_runtime_put(ctlr->dev.parent);
}

static void spi_mem_add_op_stats(struct spi_statistics __percpu *pcpu_stats,
				 const struct spi_mem_op *op, int exec_op_ret)
{
	struct spi_statistics *stats;
	u64 dummy_cycles = op->dummy.ncycles;
	u64 len, l2len;
	int ret;

	/* Transitional: account legacy dummy bytes in cycles, without rounding. */
	if (!dummy_cycles && op->dummy.nbytes) {
		ret = spi_mem_dummy_bytes_to_cycles(op);
		if (ret > 0)
			dummy_cycles = ret;
	}

	get_cpu();
	stats = this_cpu_ptr(pcpu_stats);
	u64_stats_update_begin(&stats->syncp);

	/*
	 * We do not have the concept of messages or transfers. Let's consider
	 * that one operation is equivalent to one message and one transfer.
	 */
	u64_stats_inc(&stats->messages);
	u64_stats_inc(&stats->transfers);

	/* Use the sum of all lengths as bytes count and histogram value. */
	len = op->cmd.nbytes + op->addr.nbytes + op->data.nbytes;
	u64_stats_add(&stats->bytes, len);
	l2len = min(fls(len), SPI_STATISTICS_HISTO_SIZE) - 1;
	u64_stats_inc(&stats->transfer_bytes_histo[l2len]);
	u64_stats_add(&stats->dummy_cycles, dummy_cycles);
	u64_stats_add(&stats->dummy_cycles, op->dummy.nmodecycles);

	/* Only account for data bytes as transferred bytes. */
	if (op->data.nbytes && op->data.dir == SPI_MEM_DATA_OUT)
		u64_stats_add(&stats->bytes_tx, op->data.nbytes);
	if (op->data.nbytes && op->data.dir == SPI_MEM_DATA_IN)
		u64_stats_add(&stats->bytes_rx, op->data.nbytes);

	/*
	 * A timeout is not an error, following the same behavior as
	 * spi_transfer_one_message().
	 */
	if (exec_op_ret == -ETIMEDOUT)
		u64_stats_inc(&stats->timedout);
	else if (exec_op_ret)
		u64_stats_inc(&stats->errors);

	u64_stats_update_end(&stats->syncp);
	put_cpu();
}

/**
 * spi_mem_exec_op() - Execute a memory operation
 * @mem: the SPI memory
 * @ro_op: the memory operation to execute (shall not be edited)
 *
 * Executes a memory operation.
 *
 * This function first checks that @ro_op is supported and then tries to
 * execute it.
 *
 * Return: 0 in case of success, a negative error code otherwise.
 */
int spi_mem_exec_op(struct spi_mem *mem, const struct spi_mem_op *ro_op)
{
	unsigned int tmpbufsize, xferpos = 0, totalxferlen = 0;
	struct spi_controller *ctlr = mem->spi->controller;
	struct spi_mem_op wr_op = *ro_op, *op = &wr_op;
	struct spi_transfer xfers[4] = { };
	struct spi_message msg;
	u8 *tmpbuf;
	int ret;

	if (op->panic_write) {
		if (!spi_mem_controller_is_capable(ctlr, panic_write))
			return -EOPNOTSUPP;

		/*
		 * Only support panic writes if we'll go through .exec_op().
		 * The regular SPI path (spi_sync(), etc.) explicitly mentions
		 * that it can only be used from a context that may sleep, which
		 * is not the case on a kernel panic.
		 * If this changes in the future, this could be reworked, but
		 * for now this will have to do.
		 */
		if (WARN_ON_ONCE(!ctlr->mem_ops || !ctlr->mem_ops->exec_op))
			return -EOPNOTSUPP;

		if (spi_get_csgpiod(mem->spi, 0))
			return -EPERM;

		/* On panic IRQs are disabled so we cannot wait on locks */
		if (mutex_is_locked(&ctlr->bus_lock_mutex) ||
		    mutex_is_locked(&ctlr->io_mutex)) {
			return -EPERM;
		}
	}

	/* Make sure the operation frequency is correct before going futher */
	spi_mem_adjust_op_freq(mem, op);

	ret = spi_mem_check_op(op);
	if (ret)
		return ret;

	/* Also make sure the dummy phase can be consumed by the controller */
	ret = spi_mem_convert_dummy(mem, op);
	if (ret)
		return ret;

	dev_vdbg(&mem->spi->dev,
		 "[cmd: %#04x][%dB addr: %#8llx][%u mode cycles][%u dummy cycles][%4dB %s] %d%c-%d%c-%d%c @%uHz\n",
		 op->cmd.opcode,
		 op->addr.nbytes, (op->addr.nbytes ? op->addr.val : 0),
		 op->dummy.nmodecycles, op->dummy.ncycles,
		 op->data.nbytes,
		 (op->data.nbytes ?
		  (op->data.dir == SPI_MEM_DATA_IN ? " read" : "write") :
		  "     "),
		 op->cmd.buswidth, op->cmd.dtr ? 'D' : 'S',
		 op->addr.buswidth, op->addr.dtr ? 'D' : 'S',
		 op->data.buswidth, op->data.dtr ? 'D' : 'S',
		 op->max_freq ? op->max_freq : mem->spi->max_speed_hz);

	if (!spi_mem_internal_supports_op(mem, op))
		return -EOPNOTSUPP;

	if (ctlr->mem_ops && ctlr->mem_ops->exec_op && !spi_get_csgpiod(mem->spi, 0)) {
		if (!op->panic_write) {
			ret = spi_mem_access_start(mem);
			if (ret)
				return ret;
		} else if (!pm_runtime_active(ctlr->dev.parent)) {
			return -EPERM;
		}

		trace_spi_mem_start_op(mem, op);
		ret = ctlr->mem_ops->exec_op(mem, op);
		trace_spi_mem_stop_op(mem, op);

		if (!op->panic_write)
			spi_mem_access_end(mem);

		/*
		 * Some controllers only optimize specific paths (typically the
		 * read path) and expect the core to use the regular SPI
		 * interface in other cases.
		 */
		if (!ret || (ret != -ENOTSUPP && ret != -EOPNOTSUPP)) {
			spi_mem_add_op_stats(ctlr->pcpu_statistics, op, ret);
			spi_mem_add_op_stats(mem->spi->pcpu_statistics, op, ret);

			return ret;
		}

		/* On panic write we can't fall back to the fallback SPI path */
		if (op->panic_write)
			return ret;
	}

	if (op->dummy.nmodecycles)
		return -EOPNOTSUPP;

	/*
	 * The regular SPI transfer path builds spi_transfer segments and can
	 * only express the dummy phase in bytes. Convert the cycle count back
	 * using legacy attributes when present, or the compatibility bus width,
	 * and reject operations that cannot be represented exactly.
	 */
	if (op->dummy.ncycles) {
		ret = spi_mem_compat_dummy_nbytes(op);
		if (ret < 0)
			return ret;

		op->dummy.nbytes = ret;
		op->dummy.buswidth = spi_mem_compat_dummy_buswidth(op);
		op->dummy.dtr = spi_mem_compat_dummy_dtr(op);
		op->dummy.ncycles = 0;
	}

	tmpbufsize = op->cmd.nbytes + op->addr.nbytes + op->dummy.nbytes;

	/*
	 * Allocate a buffer to transmit the CMD, ADDR cycles with kmalloc() so
	 * we're guaranteed that this buffer is DMA-able, as required by the
	 * SPI layer.
	 */
	tmpbuf = kzalloc(tmpbufsize, GFP_KERNEL | GFP_DMA);
	if (!tmpbuf)
		return -ENOMEM;

	spi_message_init(&msg);

	tmpbuf[0] = op->cmd.opcode;
	xfers[xferpos].tx_buf = tmpbuf;
	xfers[xferpos].len = op->cmd.nbytes;
	xfers[xferpos].tx_nbits = op->cmd.buswidth;
	xfers[xferpos].speed_hz = op->max_freq;
	xfers[xferpos].dtr_mode = op->cmd.dtr;
	spi_message_add_tail(&xfers[xferpos], &msg);
	xferpos++;
	totalxferlen++;

	if (op->addr.nbytes) {
		int i;

		for (i = 0; i < op->addr.nbytes; i++)
			tmpbuf[i + 1] = op->addr.val >>
					(8 * (op->addr.nbytes - i - 1));

		xfers[xferpos].tx_buf = tmpbuf + 1;
		xfers[xferpos].len = op->addr.nbytes;
		xfers[xferpos].tx_nbits = op->addr.buswidth;
		xfers[xferpos].speed_hz = op->max_freq;
		xfers[xferpos].dtr_mode = op->addr.dtr;
		spi_message_add_tail(&xfers[xferpos], &msg);
		xferpos++;
		totalxferlen += op->addr.nbytes;
	}

	if (op->dummy.nbytes) {
		memset(tmpbuf + op->addr.nbytes + 1, 0xff, op->dummy.nbytes);
		xfers[xferpos].tx_buf = tmpbuf + op->addr.nbytes + 1;
		xfers[xferpos].len = op->dummy.nbytes;
		xfers[xferpos].tx_nbits = op->dummy.buswidth;
		xfers[xferpos].dummy_data = 1;
		xfers[xferpos].speed_hz = op->max_freq;
		xfers[xferpos].dtr_mode = op->dummy.dtr;
		spi_message_add_tail(&xfers[xferpos], &msg);
		xferpos++;
		totalxferlen += op->dummy.nbytes;
	}

	if (op->data.nbytes) {
		if (op->data.dir == SPI_MEM_DATA_IN) {
			xfers[xferpos].rx_buf = op->data.buf.in;
			xfers[xferpos].rx_nbits = op->data.buswidth;
		} else {
			xfers[xferpos].tx_buf = op->data.buf.out;
			xfers[xferpos].tx_nbits = op->data.buswidth;
		}

		xfers[xferpos].len = op->data.nbytes;
		xfers[xferpos].speed_hz = op->max_freq;
		xfers[xferpos].dtr_mode = op->data.dtr;
		spi_message_add_tail(&xfers[xferpos], &msg);
		xferpos++;
		totalxferlen += op->data.nbytes;
	}

	ret = spi_sync(mem->spi, &msg);

	kfree(tmpbuf);

	if (ret)
		return ret;

	if (msg.actual_length != totalxferlen)
		return -EIO;

	return 0;
}
EXPORT_SYMBOL_GPL(spi_mem_exec_op);

/**
 * spi_mem_get_name() - Return the SPI mem device name to be used by the
 *			upper layer if necessary
 * @mem: the SPI memory
 *
 * This function allows SPI mem users to retrieve the SPI mem device name.
 * It is useful if the upper layer needs to expose a custom name for
 * compatibility reasons.
 *
 * Return: a string containing the name of the memory device to be used
 *	   by the SPI mem user
 */
const char *spi_mem_get_name(struct spi_mem *mem)
{
	return mem->name;
}
EXPORT_SYMBOL_GPL(spi_mem_get_name);

/**
 * spi_mem_set_dqs_pin_available() - Mark DQS as being available
 * @mem: the SPI memory
 *
 * When reading at high frequencies (> 100MHz), especially when DTR is enabled,
 * transfer speed is limited due to clock skews. In particular, the controller
 * does not know the board propagation delay nor the memory chip internal delay
 * (clock in to data out) and thus cannot optimize its sampling points.
 * Mitigating this limitation is possible with the addition of a data strobe
 * signal, commonly named DQS.
 *
 * Set the DQS pin boolean if the feature is available.
 */
void spi_mem_set_dqs_pin_available(struct spi_mem *mem)
{
	mem->dqs_pin = true;
}
EXPORT_SYMBOL_GPL(spi_mem_set_dqs_pin_available);

/**
 * spi_mem_dqs_is_usable() - Query whether the DQS is usable or not
 * @mem: the SPI memory
 *
 * Return: a boolean indicating whether the DQS signal is usable or not. DQS is
 * usable when the memory supports it, the line is wired and the controller is
 * capable of using it.
 */
bool spi_mem_dqs_is_usable(struct spi_mem *mem)
{
	struct spi_controller *ctlr = mem->spi->controller;

	return mem->dqs_pin && mem->dqs_wired &&
	       spi_mem_controller_is_capable(ctlr, dqs);
}
EXPORT_SYMBOL_GPL(spi_mem_dqs_is_usable);

/**
 * spi_mem_adjust_op_size() - Adjust the data size of a SPI mem operation to
 *			      match controller limitations
 * @mem: the SPI memory
 * @op: the operation to adjust
 *
 * Some controllers have FIFO limitations and must split a data transfer
 * operation into multiple ones, others require a specific alignment for
 * optimized accesses. This function allows SPI mem drivers to split a single
 * operation into multiple sub-operations when required.
 *
 * Return: a negative error code if the controller can't properly adjust @op,
 *	   0 otherwise. Note that @op->data.nbytes will be updated if @op
 *	   can't be handled in a single step.
 */
int spi_mem_adjust_op_size(struct spi_mem *mem, struct spi_mem_op *op)
{
	struct spi_controller *ctlr = mem->spi->controller;
	size_t len;
	int ret;

	ret = spi_mem_convert_dummy(mem, op);
	if (ret)
		return ret;

	if (ctlr->mem_ops && ctlr->mem_ops->adjust_op_size)
		return ctlr->mem_ops->adjust_op_size(mem, op);

	if (!ctlr->mem_ops || !ctlr->mem_ops->exec_op) {
		int dummy_nbytes;

		if (op->dummy.ncycles) {
			dummy_nbytes = spi_mem_compat_dummy_nbytes(op);
			if (dummy_nbytes < 0)
				return dummy_nbytes;
		} else {
			dummy_nbytes = op->dummy.nbytes;
		}

		len = op->cmd.nbytes + op->addr.nbytes + dummy_nbytes;

		if (len > spi_max_transfer_size(mem->spi))
			return -EINVAL;

		op->data.nbytes = min3((size_t)op->data.nbytes,
				       spi_max_transfer_size(mem->spi),
				       spi_max_message_size(mem->spi) -
				       len);
		if (!op->data.nbytes)
			return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(spi_mem_adjust_op_size);

/**
 * spi_mem_adjust_op_freq() - Adjust the frequency of a SPI mem operation to
 *			      match controller, PCB and chip limitations
 * @mem: the SPI memory
 * @op: the operation to adjust
 *
 * Some chips have per-op frequency limitations and must adapt the maximum
 * speed. This function allows SPI mem drivers to set @op->max_freq to the
 * maximum supported value.
 */
void spi_mem_adjust_op_freq(struct spi_mem *mem, struct spi_mem_op *op)
{
	if (!op->max_freq || op->max_freq > mem->spi->max_speed_hz)
		op->max_freq = mem->spi->max_speed_hz;
}
EXPORT_SYMBOL_GPL(spi_mem_adjust_op_freq);

/**
 * spi_mem_calc_op_duration() - Derives the theoretical length (in ns) of an
 *			        operation. This helps finding the best variant
 *			        among a list of possible choices.
 * @mem: the SPI memory
 * @op: the operation to benchmark
 *
 * Some chips have per-op frequency limitations, PCBs usually have their own
 * limitations as well, and controllers can support dual, quad or even octal
 * modes, sometimes in DTR. All these combinations make it impossible to
 * statically list the best combination for all situations. If we want something
 * accurate, all these combinations should be rated (eg. with a time estimate)
 * and the best pick should be taken based on these calculations.
 *
 * Returns a ns estimate for the time this op would take, except if no
 * frequency limit has been set, in this case we return the number of
 * cycles nevertheless to allow callers to distinguish which operation
 * would be the fastest at iso-frequency.
 */
u64 spi_mem_calc_op_duration(struct spi_mem *mem, struct spi_mem_op *op)
{
	u64 ncycles = 0;
	u64 ps_per_cycles, duration;

	spi_mem_adjust_op_freq(mem, op);

	if (op->max_freq) {
		ps_per_cycles = 1000000000000ULL;
		do_div(ps_per_cycles, op->max_freq);
	} else {
		/* In this case, the unit is no longer a time unit */
		ps_per_cycles = 1;
	}

	ncycles += ((op->cmd.nbytes * 8) / op->cmd.buswidth) / (op->cmd.dtr ? 2 : 1);
	ncycles += ((op->addr.nbytes * 8) / op->addr.buswidth) / (op->addr.dtr ? 2 : 1);

	/* Dummy cycles are optional for some SPI flash memory operations */
	if (op->dummy.ncycles)
		ncycles += op->dummy.ncycles;
	else if (op->dummy.nbytes)
		ncycles += ((op->dummy.nbytes * 8) / op->dummy.buswidth) /
			   (op->dummy.dtr ? 2 : 1);

	ncycles += op->dummy.nmodecycles;
	ncycles += ((op->data.nbytes * 8) / op->data.buswidth) / (op->data.dtr ? 2 : 1);

	/* Derive the duration in ps */
	duration = ncycles * ps_per_cycles;
	/* Convert into ns */
	do_div(duration, 1000);

	return duration;
}
EXPORT_SYMBOL_GPL(spi_mem_calc_op_duration);

static ssize_t spi_mem_no_dirmap_read(struct spi_mem_dirmap_desc *desc,
				      u64 offs, size_t len, void *buf)
{
	struct spi_mem_op op = *desc->info.op_tmpl;
	int ret;

	op.addr.val = desc->info.offset + offs;
	op.data.buf.in = buf;
	op.data.nbytes = len;
	ret = spi_mem_adjust_op_size(desc->mem, &op);
	if (ret)
		return ret;

	ret = spi_mem_exec_op(desc->mem, &op);
	if (ret)
		return ret;

	return op.data.nbytes;
}

static ssize_t spi_mem_no_dirmap_write(struct spi_mem_dirmap_desc *desc,
				       u64 offs, size_t len, const void *buf)
{
	struct spi_mem_op op = *desc->info.op_tmpl;
	int ret;

	op.addr.val = desc->info.offset + offs;
	op.data.buf.out = buf;
	op.data.nbytes = len;
	ret = spi_mem_adjust_op_size(desc->mem, &op);
	if (ret)
		return ret;

	ret = spi_mem_exec_op(desc->mem, &op);
	if (ret)
		return ret;

	return op.data.nbytes;
}

/**
 * spi_mem_dirmap_create() - Create a direct mapping descriptor
 * @mem: SPI mem device this direct mapping should be created for
 * @info: direct mapping information
 *
 * This function is creating a direct mapping descriptor which can then be used
 * to access the memory using spi_mem_dirmap_read() or spi_mem_dirmap_write().
 * If the SPI controller driver does not support direct mapping, this function
 * falls back to an implementation using spi_mem_exec_op(), so that the caller
 * doesn't have to bother implementing a fallback on his own.
 *
 * Return: a valid pointer in case of success, and ERR_PTR() otherwise.
 */
struct spi_mem_dirmap_desc *
spi_mem_dirmap_create(struct spi_mem *mem,
		      const struct spi_mem_dirmap_info *info)
{
	struct spi_controller *ctlr = mem->spi->controller;
	struct spi_mem_dirmap_desc *desc;
	int ret = -ENOTSUPP;

	/* Make sure the number of address cycles is between 1 and 8 bytes. */
	if (!info->primary_op_tmpl.addr.nbytes || info->primary_op_tmpl.addr.nbytes > 8)
		return ERR_PTR(-EINVAL);

	/* data.dir should either be SPI_MEM_DATA_IN or SPI_MEM_DATA_OUT. */
	if (info->primary_op_tmpl.data.dir == SPI_MEM_NO_DATA)
		return ERR_PTR(-EINVAL);

	if ((info->primary_op_tmpl.dummy.nmodecycles ||
	     info->secondary_op_tmpl.dummy.nmodecycles) &&
	    !spi_mem_supports_mode_cycles(mem))
		return ERR_PTR(-EOPNOTSUPP);

	/* Apply similar constraints to the secondary template */
	if (info->secondary_op_tmpl.cmd.opcode) {
		if (!info->secondary_op_tmpl.addr.nbytes ||
		    info->secondary_op_tmpl.addr.nbytes > 8)
			return ERR_PTR(-EINVAL);

		if (info->secondary_op_tmpl.data.dir == SPI_MEM_NO_DATA)
			return ERR_PTR(-EINVAL);

		if (!spi_mem_supports_op(mem, &info->secondary_op_tmpl))
			return ERR_PTR(-EOPNOTSUPP);

		if (ctlr->mem_ops && ctlr->mem_ops->dirmap_create &&
		    !spi_mem_controller_is_capable(ctlr, secondary_op_tmpl))
			return ERR_PTR(-EOPNOTSUPP);
	}

	desc = kzalloc_obj(*desc);
	if (!desc)
		return ERR_PTR(-ENOMEM);

	desc->mem = mem;
	desc->info = *info;
	desc->info.op_tmpl = &desc->info.primary_op_tmpl;

	ret = spi_mem_convert_dummy(mem, &desc->info.primary_op_tmpl);
	if (ret) {
		kfree(desc);
		return ERR_PTR(ret);
	}

	if (desc->info.secondary_op_tmpl.cmd.opcode) {
		ret = spi_mem_convert_dummy(mem, &desc->info.secondary_op_tmpl);
		if (ret) {
			kfree(desc);
			return ERR_PTR(ret);
		}
	}

	if (ctlr->mem_ops && ctlr->mem_ops->dirmap_create) {
		ret = spi_mem_access_start(mem);
		if (ret) {
			kfree(desc);
			return ERR_PTR(ret);
		}

		ret = ctlr->mem_ops->dirmap_create(desc);

		spi_mem_access_end(mem);
	} else {
		ret = -EOPNOTSUPP;
	}

	if (ret) {
		desc->nodirmap = true;
		if (!spi_mem_supports_op(desc->mem, &desc->info.primary_op_tmpl))
			ret = -EOPNOTSUPP;
		else
			ret = 0;
	}

	if (ret) {
		kfree(desc);
		return ERR_PTR(ret);
	}

	return desc;
}
EXPORT_SYMBOL_GPL(spi_mem_dirmap_create);

/**
 * spi_mem_dirmap_destroy() - Destroy a direct mapping descriptor
 * @desc: the direct mapping descriptor to destroy
 *
 * This function destroys a direct mapping descriptor previously created by
 * spi_mem_dirmap_create().
 */
void spi_mem_dirmap_destroy(struct spi_mem_dirmap_desc *desc)
{
	struct spi_controller *ctlr = desc->mem->spi->controller;

	if (!desc->nodirmap && ctlr->mem_ops && ctlr->mem_ops->dirmap_destroy)
		ctlr->mem_ops->dirmap_destroy(desc);

	kfree(desc);
}
EXPORT_SYMBOL_GPL(spi_mem_dirmap_destroy);

static void devm_spi_mem_dirmap_release(struct device *dev, void *res)
{
	struct spi_mem_dirmap_desc *desc = *(struct spi_mem_dirmap_desc **)res;

	spi_mem_dirmap_destroy(desc);
}

/**
 * devm_spi_mem_dirmap_create() - Create a direct mapping descriptor and attach
 *				  it to a device
 * @dev: device the dirmap desc will be attached to
 * @mem: SPI mem device this direct mapping should be created for
 * @info: direct mapping information
 *
 * devm_ variant of the spi_mem_dirmap_create() function. See
 * spi_mem_dirmap_create() for more details.
 *
 * Return: a valid pointer in case of success, and ERR_PTR() otherwise.
 */
struct spi_mem_dirmap_desc *
devm_spi_mem_dirmap_create(struct device *dev, struct spi_mem *mem,
			   const struct spi_mem_dirmap_info *info)
{
	struct spi_mem_dirmap_desc **ptr, *desc;

	ptr = devres_alloc(devm_spi_mem_dirmap_release, sizeof(*ptr),
			   GFP_KERNEL);
	if (!ptr)
		return ERR_PTR(-ENOMEM);

	desc = spi_mem_dirmap_create(mem, info);
	if (IS_ERR(desc)) {
		devres_free(ptr);
	} else {
		*ptr = desc;
		devres_add(dev, ptr);
	}

	return desc;
}
EXPORT_SYMBOL_GPL(devm_spi_mem_dirmap_create);

static int devm_spi_mem_dirmap_match(struct device *dev, void *res, void *data)
{
	struct spi_mem_dirmap_desc **ptr = res;

	if (WARN_ON(!ptr || !*ptr))
		return 0;

	return *ptr == data;
}

/**
 * devm_spi_mem_dirmap_destroy() - Destroy a direct mapping descriptor attached
 *				   to a device
 * @dev: device the dirmap desc is attached to
 * @desc: the direct mapping descriptor to destroy
 *
 * devm_ variant of the spi_mem_dirmap_destroy() function. See
 * spi_mem_dirmap_destroy() for more details.
 */
void devm_spi_mem_dirmap_destroy(struct device *dev,
				 struct spi_mem_dirmap_desc *desc)
{
	devres_release(dev, devm_spi_mem_dirmap_release,
		       devm_spi_mem_dirmap_match, desc);
}
EXPORT_SYMBOL_GPL(devm_spi_mem_dirmap_destroy);

/**
 * spi_mem_dirmap_read() - Read data through a direct mapping
 * @desc: direct mapping descriptor
 * @offs: offset to start reading from. Note that this is not an absolute
 *	  offset, but the offset within the direct mapping which already has
 *	  its own offset
 * @len: length in bytes
 * @buf: destination buffer. This buffer must be DMA-able
 *
 * This function reads data from a memory device using a direct mapping
 * previously instantiated with spi_mem_dirmap_create().
 *
 * Return: the amount of data read from the memory device or a negative error
 * code. Note that the returned size might be smaller than @len, and the caller
 * is responsible for calling spi_mem_dirmap_read() again when that happens.
 */
ssize_t spi_mem_dirmap_read(struct spi_mem_dirmap_desc *desc,
			    u64 offs, size_t len, void *buf)
{
	struct spi_controller *ctlr = desc->mem->spi->controller;
	ssize_t ret;

	if (desc->info.op_tmpl->data.dir != SPI_MEM_DATA_IN)
		return -EINVAL;

	if (!len)
		return 0;

	if (desc->nodirmap) {
		ret = spi_mem_no_dirmap_read(desc, offs, len, buf);
	} else if (ctlr->mem_ops && ctlr->mem_ops->dirmap_read) {
		ret = spi_mem_access_start(desc->mem);
		if (ret)
			return ret;

		ret = ctlr->mem_ops->dirmap_read(desc, offs, len, buf);

		spi_mem_access_end(desc->mem);
	} else {
		ret = -ENOTSUPP;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(spi_mem_dirmap_read);

/**
 * spi_mem_dirmap_write() - Write data through a direct mapping
 * @desc: direct mapping descriptor
 * @offs: offset to start writing from. Note that this is not an absolute
 *	  offset, but the offset within the direct mapping which already has
 *	  its own offset
 * @len: length in bytes
 * @buf: source buffer. This buffer must be DMA-able
 *
 * This function writes data to a memory device using a direct mapping
 * previously instantiated with spi_mem_dirmap_create().
 *
 * Return: the amount of data written to the memory device or a negative error
 * code. Note that the returned size might be smaller than @len, and the caller
 * is responsible for calling spi_mem_dirmap_write() again when that happens.
 */
ssize_t spi_mem_dirmap_write(struct spi_mem_dirmap_desc *desc,
			     u64 offs, size_t len, const void *buf)
{
	struct spi_controller *ctlr = desc->mem->spi->controller;
	ssize_t ret;

	if (desc->info.op_tmpl->data.dir != SPI_MEM_DATA_OUT)
		return -EINVAL;

	if (!len)
		return 0;

	if (desc->nodirmap) {
		ret = spi_mem_no_dirmap_write(desc, offs, len, buf);
	} else if (ctlr->mem_ops && ctlr->mem_ops->dirmap_write) {
		ret = spi_mem_access_start(desc->mem);
		if (ret)
			return ret;

		ret = ctlr->mem_ops->dirmap_write(desc, offs, len, buf);

		spi_mem_access_end(desc->mem);
	} else {
		ret = -ENOTSUPP;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(spi_mem_dirmap_write);

static inline struct spi_mem_driver *to_spi_mem_drv(struct device_driver *drv)
{
	return container_of(drv, struct spi_mem_driver, spidrv.driver);
}

static int spi_mem_read_status(struct spi_mem *mem,
			       const struct spi_mem_op *op,
			       u16 *status)
{
	const u8 *bytes = (u8 *)op->data.buf.in;
	int ret;

	ret = spi_mem_exec_op(mem, op);
	if (ret)
		return ret;

	if (op->data.nbytes > 1)
		*status = ((u16)bytes[0] << 8) | bytes[1];
	else
		*status = bytes[0];

	return 0;
}

/**
 * spi_mem_poll_status() - Poll memory device status
 * @mem: SPI memory device
 * @op: the memory operation to execute
 * @mask: status bitmask to ckeck
 * @match: (status & mask) expected value
 * @initial_delay_us: delay in us before starting to poll
 * @polling_delay_us: time to sleep between reads in us
 * @timeout_ms: timeout in milliseconds
 *
 * This function polls a status register and returns when
 * (status & mask) == match or when the timeout has expired.
 *
 * Return: 0 in case of success, -ETIMEDOUT in case of error,
 *         -EOPNOTSUPP if not supported.
 */
int spi_mem_poll_status(struct spi_mem *mem,
			const struct spi_mem_op *op,
			u16 mask, u16 match,
			unsigned long initial_delay_us,
			unsigned long polling_delay_us,
			u16 timeout_ms)
{
	struct spi_controller *ctlr = mem->spi->controller;
	struct spi_mem_op eval_op = *op;
	int ret = -EOPNOTSUPP;
	int read_status_ret;
	u16 status;

	if (op->data.nbytes < 1 || op->data.nbytes > 2 ||
	    op->data.dir != SPI_MEM_DATA_IN)
		return -EINVAL;

	if (ctlr->mem_ops && ctlr->mem_ops->poll_status && !spi_get_csgpiod(mem->spi, 0)) {
		ret = spi_mem_check_op(&eval_op);
		if (ret)
			return ret;

		ret = spi_mem_convert_dummy(mem, &eval_op);
		if (ret)
			return ret;

		ret = spi_mem_access_start(mem);
		if (ret)
			return ret;

		ret = ctlr->mem_ops->poll_status(mem, &eval_op, mask, match,
						 initial_delay_us, polling_delay_us,
						 timeout_ms);

		spi_mem_access_end(mem);
	}

	if (ret == -EOPNOTSUPP) {
		if (!spi_mem_supports_op(mem, op))
			return ret;

		if (initial_delay_us < 10)
			udelay(initial_delay_us);
		else
			usleep_range((initial_delay_us >> 2) + 1,
				     initial_delay_us);

		ret = read_poll_timeout(spi_mem_read_status, read_status_ret,
					(read_status_ret || ((status) & mask) == match),
					polling_delay_us, timeout_ms * 1000, false, mem,
					op, &status);
		if (read_status_ret)
			return read_status_ret;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(spi_mem_poll_status);

static int spi_mem_probe(struct spi_device *spi)
{
	struct spi_mem_driver *memdrv = to_spi_mem_drv(spi->dev.driver);
	struct spi_controller *ctlr = spi->controller;
	struct spi_mem *mem;

	mem = devm_kzalloc_obj(&spi->dev, *mem);
	if (!mem)
		return -ENOMEM;

	mem->spi = spi;
	mem->dqs_wired = !device_property_read_bool(&spi->dev,
						    "spi-dqs-not-wired");

	if (ctlr->mem_ops && ctlr->mem_ops->get_name)
		mem->name = ctlr->mem_ops->get_name(mem);
	else
		mem->name = dev_name(&spi->dev);

	if (IS_ERR_OR_NULL(mem->name))
		return PTR_ERR_OR_ZERO(mem->name);

	spi_set_drvdata(spi, mem);

	return memdrv->probe(mem);
}

static void spi_mem_remove(struct spi_device *spi)
{
	struct spi_mem_driver *memdrv = to_spi_mem_drv(spi->dev.driver);
	struct spi_mem *mem = spi_get_drvdata(spi);

	if (memdrv->remove)
		memdrv->remove(mem);
}

static void spi_mem_shutdown(struct spi_device *spi)
{
	struct spi_mem_driver *memdrv = to_spi_mem_drv(spi->dev.driver);
	struct spi_mem *mem = spi_get_drvdata(spi);

	if (memdrv->shutdown)
		memdrv->shutdown(mem);
}

/**
 * spi_mem_driver_register_with_owner() - Register a SPI memory driver
 * @memdrv: the SPI memory driver to register
 * @owner: the owner of this driver
 *
 * Registers a SPI memory driver.
 *
 * Return: 0 in case of success, a negative error core otherwise.
 */

int spi_mem_driver_register_with_owner(struct spi_mem_driver *memdrv,
				       struct module *owner)
{
	memdrv->spidrv.probe = spi_mem_probe;
	memdrv->spidrv.remove = spi_mem_remove;
	memdrv->spidrv.shutdown = spi_mem_shutdown;

	return __spi_register_driver(owner, &memdrv->spidrv);
}
EXPORT_SYMBOL_GPL(spi_mem_driver_register_with_owner);

/**
 * spi_mem_driver_unregister() - Unregister a SPI memory driver
 * @memdrv: the SPI memory driver to unregister
 *
 * Unregisters a SPI memory driver.
 */
void spi_mem_driver_unregister(struct spi_mem_driver *memdrv)
{
	spi_unregister_driver(&memdrv->spidrv);
}
EXPORT_SYMBOL_GPL(spi_mem_driver_unregister);
