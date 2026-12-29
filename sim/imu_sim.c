// SPDX-License-Identifier: GPL-2.0
/*
 * imu_sim : controleur SPI virtuel + capteur IMU simule + IRQ Data Ready
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/spi/spi.h>
#include <linux/platform_device.h>
#include <linux/timer.h>
#include <linux/spinlock.h>
#include <linux/jiffies.h>
#include <linux/string.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/irq_sim.h>
#include <linux/interrupt.h>

#define REG_WHO_AM_I     0x00
#define REG_CTRL         0x01
#define REG_SMPLRT_DIV   0x02
#define REG_INT_ENABLE   0x03
#define REG_INT_STATUS   0x04
#define REG_THRESHOLD    0x05
#define REG_ACCEL_X_H    0x10
#define REG_ACCEL_Y_H    0x12
#define REG_ACCEL_Z_H    0x14
#define REG_GYRO_X_H     0x16
#define REG_GYRO_Y_H     0x18
#define REG_GYRO_Z_H     0x1A
#define REG_COUNT        0x20

#define WHO_AM_I_VALUE   0x68
#define CMD_READ         0x80
#define CTRL_ENABLE      BIT(0)
#define INT_DATA_READY   BIT(0)

static struct {
	u8 regs[REG_COUNT];
	spinlock_t lock;
	u32 count;
	struct timer_list timer;
} sim;

static struct platform_device *sim_pdev;
static struct spi_controller *sim_ctlr;
static struct spi_device *sim_spi;

/* Interruption simulee */
static struct fwnode_handle *sim_fwnode;
static struct irq_domain *sim_domain;
static int sim_irq;

static void put_axis(unsigned int reg, s16 val)
{
	sim.regs[reg]     = ((u16)val) >> 8;
	sim.regs[reg + 1] = ((u16)val) & 0xff;
}

static s16 tri(u32 n, u32 period, s16 amp)
{
	u32 p = n % period;
	u32 half = period / 2;
	s32 v = (p < half) ? (s32)p : (s32)(period - p);

	return (s16)((v * 2 * amp) / (s32)half - amp);
}

static void sim_write_reg(u8 addr, u8 val)
{
	switch (addr) {
	case REG_CTRL:
	case REG_SMPLRT_DIV:
	case REG_INT_ENABLE:
	case REG_THRESHOLD:
		sim.regs[addr] = val;
		break;
	case REG_INT_STATUS:
		sim.regs[addr] &= ~val;
		break;
	default:
		break;
	}
}

/* Timer : nouvelle mesure, puis "sonnette" (IRQ Data Ready) */
static void sim_tick(struct timer_list *t)
{
	unsigned long flags;
	bool fire = false;
	u8 div;

	spin_lock_irqsave(&sim.lock, flags);
	if (sim.regs[REG_CTRL] & CTRL_ENABLE) {
		sim.count++;
		put_axis(REG_ACCEL_X_H, tri(sim.count, 100, 8000));
		put_axis(REG_ACCEL_Y_H, tri(sim.count + 25, 100, 8000));
		put_axis(REG_ACCEL_Z_H, 16384 + tri(sim.count + 50, 100, 500));
		put_axis(REG_GYRO_X_H,  tri(sim.count + 10, 60, 2000));
		put_axis(REG_GYRO_Y_H,  tri(sim.count + 20, 60, 2000));
		put_axis(REG_GYRO_Z_H,  tri(sim.count + 30, 60, 2000));
		sim.regs[REG_INT_STATUS] |= INT_DATA_READY;
		if (sim.regs[REG_INT_ENABLE] & INT_DATA_READY)
			fire = true;
	}
	div = sim.regs[REG_SMPLRT_DIV];
	spin_unlock_irqrestore(&sim.lock, flags);

	if (fire && sim_irq > 0)
		irq_set_irqchip_state(sim_irq, IRQCHIP_STATE_PENDING, true);

	mod_timer(&sim.timer, jiffies + msecs_to_jiffies(1 + div));
}

static int sim_transfer_one_message(struct spi_controller *ctlr,
				    struct spi_message *msg)
{
	struct spi_transfer *xfer;
	bool have_cmd = false, is_read = false;
	u8 addr = 0;
	unsigned long flags;

	spin_lock_irqsave(&sim.lock, flags);

	list_for_each_entry(xfer, &msg->transfers, transfer_list) {
		const u8 *tx = xfer->tx_buf;
		u8 *rx = xfer->rx_buf;
		unsigned int i;

		for (i = 0; i < xfer->len; i++) {
			u8 out = 0;

			if (!have_cmd) {
				u8 cmd = tx ? tx[i] : 0;

				is_read = cmd & CMD_READ;
				addr = cmd & 0x7f;
				have_cmd = true;
			} else if (is_read) {
				out = (addr < REG_COUNT) ? sim.regs[addr] : 0xff;
				addr++;
			} else {
				if (addr < REG_COUNT)
					sim_write_reg(addr, tx ? tx[i] : 0);
				addr++;
			}
			if (rx)
				rx[i] = out;
		}
		msg->actual_length += xfer->len;
	}

	spin_unlock_irqrestore(&sim.lock, flags);

	msg->status = 0;
	spi_finalize_current_message(ctlr);
	return 0;
}

static void sim_set_cs(struct spi_device *spi, bool enable)
{
}

static int __init imu_sim_init(void)
{
	struct spi_board_info info = {};
	u8 cmd, id = 0, buf[6] = {};
	int ret;

	spin_lock_init(&sim.lock);

	memset(sim.regs, 0, sizeof(sim.regs));
	sim.regs[REG_WHO_AM_I]   = WHO_AM_I_VALUE;
	sim.regs[REG_SMPLRT_DIV] = 9;
	put_axis(REG_ACCEL_Z_H, 16384);

	sim_pdev = platform_device_register_simple("imu_sim_ctlr", -1, NULL, 0);
	if (IS_ERR(sim_pdev))
		return PTR_ERR(sim_pdev);

	/* Ligne d'interruption virtuelle (la "sonnette") */
	sim_fwnode = irq_domain_alloc_named_fwnode("imu_sim_irq");
	if (!sim_fwnode) {
		ret = -ENOMEM;
		goto err_pdev;
	}
	sim_domain = irq_domain_create_sim(sim_fwnode, 1);
	if (IS_ERR(sim_domain)) {
		ret = PTR_ERR(sim_domain);
		goto err_fwnode;
	}
	sim_irq = irq_create_mapping(sim_domain, 0);
	if (!sim_irq) {
		ret = -EINVAL;
		goto err_domain;
	}

	sim_ctlr = spi_alloc_host(&sim_pdev->dev, 0);
	if (!sim_ctlr) {
		ret = -ENOMEM;
		goto err_irq;
	}
	sim_ctlr->bus_num = -1;
	sim_ctlr->num_chipselect = 1;
	sim_ctlr->mode_bits = SPI_MODE_0 | SPI_MODE_1 | SPI_MODE_2 | SPI_MODE_3;
	sim_ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	sim_ctlr->max_speed_hz = 10000000;
	sim_ctlr->set_cs = sim_set_cs;
	sim_ctlr->transfer_one_message = sim_transfer_one_message;

	ret = spi_register_controller(sim_ctlr);
	if (ret) {
		spi_controller_put(sim_ctlr);
		goto err_irq;
	}

	strscpy(info.modalias, "imu_sim_dev", sizeof(info.modalias));
	info.max_speed_hz = 1000000;
	info.chip_select = 0;
	info.mode = SPI_MODE_0;
	info.irq = sim_irq;              /* le capteur "branche" sa broche INT */

	sim_spi = spi_new_device(sim_ctlr, &info);
	if (!sim_spi) {
		ret = -ENODEV;
		goto err_ctlr;
	}

	cmd = CMD_READ | REG_WHO_AM_I;
	ret = spi_write_then_read(sim_spi, &cmd, 1, &id, 1);
	pr_info("imu_sim: test SPI WHO_AM_I = 0x%02x (ret=%d)\n", id, ret);

	cmd = CMD_READ | REG_ACCEL_X_H;
	ret = spi_write_then_read(sim_spi, &cmd, 1, buf, 6);
	pr_info("imu_sim: test lecture accel = %02x %02x %02x %02x %02x %02x (ret=%d)\n",
		buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], ret);

	timer_setup(&sim.timer, sim_tick, 0);
	mod_timer(&sim.timer, jiffies + msecs_to_jiffies(10));

	pr_info("imu_sim: controleur SPI virtuel pret (spi%d), irq=%d\n",
		sim_ctlr->bus_num, sim_irq);
	return 0;

err_ctlr:
	spi_unregister_controller(sim_ctlr);
err_irq:
	irq_dispose_mapping(sim_irq);
err_domain:
	irq_domain_remove_sim(sim_domain);
err_fwnode:
	irq_domain_free_fwnode(sim_fwnode);
err_pdev:
	platform_device_unregister(sim_pdev);
	return ret;
}

static void __exit imu_sim_exit(void)
{
	timer_delete_sync(&sim.timer);
	spi_unregister_device(sim_spi);
	spi_unregister_controller(sim_ctlr);
	irq_dispose_mapping(sim_irq);
	irq_domain_remove_sim(sim_domain);
	irq_domain_free_fwnode(sim_fwnode);
	platform_device_unregister(sim_pdev);
	pr_info("imu_sim: decharge\n");
}

module_init(imu_sim_init);
module_exit(imu_sim_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Khadija Aalla");
MODULE_DESCRIPTION("Controleur SPI virtuel, capteur IMU simule et IRQ");
