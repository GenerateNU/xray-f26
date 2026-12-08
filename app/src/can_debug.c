/*
 * CAN debug firmware for Lux-Ray (STM32G491, FDCAN2 on PB12/PB13)
 *
 * Same file for both boards:
 *   Motor board: CAN_ROLE_SENDER 1  -> sends a frame every second, reports ACK/errors
 *   Main board:  CAN_ROLE_SENDER 0  -> just listens (and ACKs), prints every frame it gets
 *
 * Every print goes to the Zephyr console (route it to USART2 / DBG_TX PA2).
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>
#include <soc.h> /* STM32 CMSIS headers, for raw FDCAN2 register reads */

/* ---------------- configuration ---------------- */
#define CAN_ROLE_SENDER 1        /* 1 = motor board (sender), 0 = main board (receiver) */
#define TEST_BITRATE    500000   /* force the SAME value on both boards */
#define TEST_ID         0x201
/* ------------------------------------------------ */

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

static atomic_t tx_ok_count;
static atomic_t tx_err_count;
static volatile int last_tx_err;

CAN_MSGQ_DEFINE(dbg_rx_msgq, 16);

static const char *state_str(enum can_state s)
{
	switch (s) {
	case CAN_STATE_ERROR_ACTIVE:  return "ERROR_ACTIVE (healthy)";
	case CAN_STATE_ERROR_WARNING: return "ERROR_WARNING (err cnt >= 96)";
	case CAN_STATE_ERROR_PASSIVE: return "ERROR_PASSIVE (err cnt >= 128)";
	case CAN_STATE_BUS_OFF:       return "BUS_OFF";
	case CAN_STATE_STOPPED:       return "STOPPED (can_start not called / failed)";
	default:                      return "UNKNOWN";
	}
}

/* FDCAN PSR.LEC = last protocol error the controller saw */
static const char *lec_str(uint32_t lec)
{
	switch (lec) {
	case 0: return "none";
	case 1: return "STUFF error (bitrate mismatch / noise)";
	case 2: return "FORM error (bitrate mismatch / noise)";
	case 3: return "ACK error (nobody acknowledged the frame)";
	case 4: return "BIT1 error (sent recessive, read dominant: bus stuck/short)";
	case 5: return "BIT0 error (sent dominant, read recessive: transceiver not driving / RX not seeing bus)";
	case 6: return "CRC error (bitrate mismatch / noise)";
	case 7: return "no change since last read";
	default: return "?";
	}
}

static const char *act_str(uint32_t act)
{
	switch (act) {
	case 0: return "synchronizing";
	case 1: return "idle";
	case 2: return "receiver";
	case 3: return "transmitter";
	default: return "?";
	}
}

static const char *send_ret_str(int ret)
{
	switch (ret) {
	case 0:            return "queued OK";
	case -EAGAIN:      return "timeout: no free TX buffer (earlier frames still retrying -> likely no ACK)";
	case -ENETDOWN:    return "controller STOPPED";
	case -ENETUNREACH: return "controller BUS-OFF";
	case -EIO:         return "general I/O error";
	case -EINVAL:      return "invalid frame";
	case -ENOTSUP:     return "frame type not supported";
	default:           return "other error";
	}
}

/* Runs in ISR context: keep it short */
static void tx_done(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (error == 0) {
		atomic_inc(&tx_ok_count);
	} else {
		atomic_inc(&tx_err_count);
		last_tx_err = error;
	}
}

/* Runs in ISR context */
static void state_cb(const struct device *dev, enum can_state state,
		     struct can_bus_err_cnt err, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	printk("[ISR] state change -> %s  TEC=%u REC=%u\n",
	       state_str(state), err.tx_err_cnt, err.rx_err_cnt);
}

static void dump_fdcan2_regs(void)
{
#ifdef FDCAN2
	uint32_t psr = FDCAN2->PSR; /* note: reading PSR resets LEC to 7 */
	uint32_t ecr = FDCAN2->ECR;

	printk("  FDCAN2 PSR=0x%08x  LEC=%u: %s\n", psr, psr & 0x7, lec_str(psr & 0x7));
	printk("               activity=%s  EP=%u EW=%u BO=%u\n",
	       act_str((psr >> 3) & 0x3), (psr >> 5) & 1, (psr >> 6) & 1, (psr >> 7) & 1);
	printk("  FDCAN2 ECR=0x%08x  TEC=%u REC=%u RP=%u CEL=%u\n",
	       ecr, ecr & 0xFF, (ecr >> 8) & 0x7F, (ecr >> 15) & 1, (ecr >> 16) & 0xFF);
#else
	printk("  (FDCAN2 registers not available in this build)\n");
#endif
}

static void print_status(const char *tag)
{
	enum can_state state;
	struct can_bus_err_cnt err;
	int ret = can_get_state(can_dev, &state, &err);

	printk("[%s] can_get_state ret=%d  state=%s  TEC=%u REC=%u\n",
	       tag, ret, state_str(state), err.tx_err_cnt, err.rx_err_cnt);
	printk("  tx_ok(ACKed)=%ld  tx_err=%ld  last_tx_err=%d\n",
	       (long)atomic_get(&tx_ok_count), (long)atomic_get(&tx_err_count), last_tx_err);
	dump_fdcan2_regs();
}

static int can_debug_init(void)
{
	int ret;
	uint32_t core_clk = 0;
	struct can_timing t;

	printk("\n\n========== CAN DEBUG (%s) ==========\n",
	       CAN_ROLE_SENDER ? "MOTOR / SENDER" : "MAIN / RECEIVER");
	printk("device: %s\n", can_dev->name);

	if (!device_is_ready(can_dev)) {
		printk("ERR: CAN device not ready -> driver init failed (clock source / pinctrl / DT)\n");
		return -ENODEV;
	}
	printk("device ready\n");

	ret = can_get_core_clock(can_dev, &core_clk);
	printk("FDCAN core clock: %u Hz (ret %d)\n", core_clk, ret);

	ret = can_calc_timing(can_dev, &t, TEST_BITRATE, 875);
	if (ret < 0) {
		printk("ERR: cannot reach %u bps from this clock (ret %d)\n", TEST_BITRATE, ret);
	} else {
		uint32_t tq = 1 + t.prop_seg + t.phase_seg1 + t.phase_seg2;
		printk("timing for %u bps: prescaler=%u prop=%u ps1=%u ps2=%u sjw=%u (%u tq/bit)\n",
		       TEST_BITRATE, t.prescaler, t.prop_seg, t.phase_seg1, t.phase_seg2, t.sjw, tq);
		printk("  -> actual bitrate %u bps, sample point error %d permille\n",
		       core_clk / (t.prescaler * tq), ret);
	}

	ret = can_set_bitrate(can_dev, TEST_BITRATE);
	printk("can_set_bitrate(%u) ret=%d\n", TEST_BITRATE, ret);

	ret = can_set_mode(can_dev, CAN_MODE_NORMAL);
	printk("can_set_mode(NORMAL) ret=%d\n", ret);

	can_set_state_change_callback(can_dev, state_cb, NULL);

	if (!CAN_ROLE_SENDER) {
		const struct can_filter accept_all = { .id = 0, .mask = 0, .flags = 0 };

		ret = can_add_rx_filter_msgq(can_dev, &dbg_rx_msgq, &accept_all);
		printk("can_add_rx_filter_msgq ret=%d (>=0 is filter id)\n", ret);
	}

	ret = can_start(can_dev);
	printk("can_start ret=%d\n", ret);

	print_status("after start");
	return ret;
}

int main(void)
{
	if (can_debug_init() != 0) {
		printk("CAN init FAILED, still looping to print status\n");
	}

#if CAN_ROLE_SENDER
	uint8_t n = 0;

	while (1) {
		struct can_frame f = {
			.id = TEST_ID,
			.flags = 0,
			.dlc = 1,
			.data = { n },
		};
		int64_t t0 = k_uptime_get();
		int ret = can_send(can_dev, &f, K_MSEC(100), tx_done, NULL);

		printk("\n--- send #%u id=0x%03x: ret=%d (%s), took %lld ms\n",
		       n, TEST_ID, ret, send_ret_str(ret), k_uptime_get() - t0);

		k_msleep(50); /* give it time to finish or fail */
		print_status("50 ms after send");

		n++;
		k_msleep(1000);
	}
#else
	struct can_frame rx;

	while (1) {
		if (k_msgq_get(&dbg_rx_msgq, &rx, K_MSEC(1000)) == 0) {
			printk("\nRX id=0x%03x dlc=%u data[0]=0x%02x\n", rx.id, rx.dlc, rx.data[0]);
		} else {
			printk("\n(no frame in last 1 s)\n");
		}
		print_status("receiver");
	}
#endif
	return 0;
}
