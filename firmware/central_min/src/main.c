/*
 * Minimal Central HIDS test for XIAO nRF52840
 * Step 4: Connect to ThinkBook KB Pro with SMP Just Works pairing
 */
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/crypto.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio.h>
#include <nrf_gpio.h>
#if IS_ENABLED(CONFIG_BT_SMP)
#include <psa/crypto.h>
#endif

/* XIAO nRF52840 LEDs: Red=P0.26, Green=P0.30, Blue=P0.06, active low */
#define RED_LED_PIN   26
#define GREEN_LED_PIN 30
#define BLUE_LED_PIN  6

/* Direct NRF GPIO register access - works before GPIO driver init */
static void led_init(void)
{
	nrf_gpio_cfg_output(RED_LED_PIN);
	nrf_gpio_cfg_output(GREEN_LED_PIN);
	nrf_gpio_cfg_output(BLUE_LED_PIN);
	/* Active low: set high = off */
	nrf_gpio_pin_write(RED_LED_PIN, 1);
	nrf_gpio_pin_write(GREEN_LED_PIN, 1);
	nrf_gpio_pin_write(BLUE_LED_PIN, 1);
}

static void led_set(int pin, int on)
{
	/* Active low: on=0, off=1 */
	nrf_gpio_pin_write(pin, on ? 0 : 1);
}

/* SYS_INIT hooks to diagnose where hang occurs
 *
 * Fine-grained P30 diagnosis:
 *   Red only        = P0 reached, P29 not reached (before clock_control)
 *   Red+Blue        = P29 reached (before P30 clock_control/kheap/mem_slab)
 *   Red+Blue+Green  = P31 reached (after P30 clock_control/kheap/mem_slab)
 *   Green only      = P39 reached (after all P30, before P40 gpio/mpsl)
 *   Green+Blue      = P45 reached (after gpio/mpsl/hw_cc3xx)
 *   Green+Blue+Red  = P55 reached (after entropy)
 *   All off         = P65 reached (after uart_console)
 *   All on          = POST_KERNEL reached
 *   Blue only       = APPLICATION reached
 */
static int diag_pk1_p0(void)
{
	led_init();
	/* Blink Red slowly to distinguish hang vs reset loop:
	 * - Steady Red = hang (CPU stopped)
	 * - Blinking Red = reset loop (CPU restarting repeatedly)
	 */
	for (int i = 0; i < 3; i++) {
		led_set(RED_LED_PIN, 1);
		/* Use busy-wait since k_msleep may not work yet at P0 */
		for (volatile int j = 0; j < 2000000; j++) {
		}
		led_set(RED_LED_PIN, 0);
		for (volatile int j = 0; j < 2000000; j++) {
		}
	}
	led_set(RED_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_pk1_p0, PRE_KERNEL_1, 0);

static int diag_pk1_p29(void)
{
	/* Just before P30 (clock_control/kheap/mem_slab) */
	led_set(BLUE_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_pk1_p29, PRE_KERNEL_1, 29);

static int diag_pk1_p31(void)
{
	/* Just after P30 (clock_control/kheap/mem_slab) */
	led_set(GREEN_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_pk1_p31, PRE_KERNEL_1, 31);

static int diag_pk1_p39(void)
{
	/* After all P30, before P40 gpio/mpsl/hw_cc3xx */
	led_set(RED_LED_PIN, 0);
	return 0;
}
SYS_INIT(diag_pk1_p39, PRE_KERNEL_1, 39);

static int diag_pk1_p45(void)
{
	/* After gpio/mpsl/hw_cc3xx (P40), before entropy (P50) */
	led_set(BLUE_LED_PIN, 0);
	return 0;
}
SYS_INIT(diag_pk1_p45, PRE_KERNEL_1, 45);

static int diag_pk1_p55(void)
{
	/* After entropy (P50), before uart (P50 sub) */
	led_set(GREEN_LED_PIN, 0);
	return 0;
}
SYS_INIT(diag_pk1_p55, PRE_KERNEL_1, 55);

static int diag_pk1_p65(void)
{
	/* After uart_console (P60) */
	led_set(RED_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_pk1_p65, PRE_KERNEL_1, 65);

static int diag_post_kernel(void)
{
	/* All on = reached POST_KERNEL */
	led_set(RED_LED_PIN, 1);
	led_set(GREEN_LED_PIN, 1);
	led_set(BLUE_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_post_kernel, POST_KERNEL, 0);

static int diag_application(void)
{
	/* Blue only = reached APPLICATION init */
	led_set(RED_LED_PIN, 0);
	led_set(GREEN_LED_PIN, 0);
	led_set(BLUE_LED_PIN, 1);
	return 0;
}
SYS_INIT(diag_application, APPLICATION, 0);

static struct bt_conn *default_conn;

/* Diagnostic: SMP raw failure reasons (set by patched smp.c) */
volatile uint8_t smp_peer_fail_reason = 0;
volatile uint8_t smp_local_fail_reason = 0;
volatile uint8_t smp_complete_status = 0;

/* Diagnostic: Oberon driver trace (set by patched oberon_key_management.c) */
volatile int oberon_gen_key_called = 0;
volatile unsigned int oberon_gen_key_type = 0;
volatile int oberon_gen_ecc_key_pair_generate_defined = 0;
volatile int oberon_gen_is_ecc_key_pair = 0;

/* Diagnostic: Oberon EC key trace (set by patched oberon_ec_keys.c) */
volatile int oberon_ec_key_called = 0;
volatile unsigned int oberon_ec_key_bits = 0;
volatile int oberon_ec_secp_r1_256_defined = 0;
volatile int oberon_ec_secp_defined = 0;
volatile int oberon_ec_buffer_too_small = 0;
volatile int oberon_ec_rand_failed = 0;
volatile int oberon_ec_rand_status = 0;

/* Diagnostic: DRBG wrapper trace (set by patched psa_crypto_driver_wrappers.c) */
volatile int wrapper_get_random_called = 0;
volatile int wrapper_ctr_drbg_defined = 0;
volatile int wrapper_hmac_drbg_defined = 0;

/* Diagnostic: tf-psa-crypto random internal trace */
volatile int tfpsa_gen_random_internal_called = 0;
volatile int tfpsa_external_rng_defined = 0;
volatile int tfpsa_external_rng_status = 0;

/* Diagnostic: oberon-psa-crypto psa_generate_random trace */
volatile int oberon_psa_generate_random_called = 0;
volatile int oberon_psa_gen_random_past_guard = 0;

#if IS_ENABLED(CONFIG_BT_SMP)
/* SMP authentication callbacks - Just Works (no MITM, no user confirmation) */
static void pairing_complete(struct bt_conn *conn, bool bonded)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("PAIRING COMPLETE with %s (bonded=%d)\n", addr, bonded);
}

static void pairing_failed(struct bt_conn *conn, enum bt_security_err reason)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("PAIRING FAILED with %s (reason=%d (%s))\n",
	       addr, reason, bt_security_err_to_str(reason));
	printk("  RAW: peer=0x%02x local=0x%02x complete_status=0x%02x\n",
	       smp_peer_fail_reason, smp_local_fail_reason, smp_complete_status);
	smp_peer_fail_reason = 0;
	smp_local_fail_reason = 0;
	smp_complete_status = 0;
}

/* Just Works: auto-accept pairing confirmation */
static void pairing_confirm(struct bt_conn *conn)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("PAIRING CONFIRM (Just Works) for %s -> auto-accept\n", addr);
	bt_conn_auth_pairing_confirm(conn);
}

/* Cancel callback (required when pairing_confirm is set) */
static void pairing_cancel(struct bt_conn *conn)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("PAIRING CANCEL for %s\n", addr);
}

/* pairing_accept: inspect peer's Pairing Request/Response before accepting */
static enum bt_security_err pairing_accept(struct bt_conn *conn,
					   const struct bt_conn_pairing_feat *feat)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("PAIRING ACCEPT from %s:\n", addr);
	printk("  io_capability=0x%02x oob=0x%02x auth_req=0x%02x\n",
	       feat->io_capability, feat->oob_data_flag, feat->auth_req);
	printk("  max_key=%u init_key=0x%02x resp_key=0x%02x\n",
	       feat->max_enc_key_size, feat->init_key_dist, feat->resp_key_dist);
	/* Decode auth_req bits: bit6=SC, bit3=KP, bit1=MITM, bit0=Bonding */
	printk("  auth_req bits: %s%s%s%s\n",
	       (feat->auth_req & 0x40) ? "SC " : "",
	       (feat->auth_req & 0x08) ? "KP " : "",
	       (feat->auth_req & 0x04) ? "MITM " : "",
	       (feat->auth_req & 0x01) ? "Bonding " : "");
	return BT_SECURITY_ERR_SUCCESS;
}

static struct bt_conn_auth_cb auth_cb = {
	.pairing_accept = pairing_accept,
	.pairing_confirm = pairing_confirm,
	.cancel = pairing_cancel,
};

static struct bt_conn_auth_info_cb auth_info_cb = {
	.pairing_complete = pairing_complete,
	.pairing_failed = pairing_failed,
};
#endif /* CONFIG_BT_SMP */

#if IS_ENABLED(CONFIG_BT_SMP)
static void security_changed(struct bt_conn *conn, bt_security_t level,
			     enum bt_security_err err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	if (err) {
		printk("SECURITY FAILED with %s (level %d, err=%d (%s))\n",
		       addr, level, err, bt_security_err_to_str(err));
	} else {
		printk("SECURITY CHANGED with %s (level %d)\n", addr, level);
	}
}
#endif

static void device_found(const struct bt_le_scan_recv_info *info,
			 struct net_buf_simple *ad)
{
	char addr_str[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(info->addr, addr_str, sizeof(addr_str));

	/* Scan all AD fields: look for HOGP UUID (0x1812) and device name */
	bool is_hogp = false;
	char name[64] = "<unknown>";

	while (ad->len > 1) {
		uint8_t len = net_buf_simple_pull_u8(ad);
		if (len == 0) break;
		if (len > ad->len) break;
		uint8_t type = net_buf_simple_pull_u8(ad);
		uint8_t data_len = len - 1;

		/* Check for HOGP UUID 0x1812 in service UUIDs */
		if ((type == BT_DATA_UUID16_SOME || type == BT_DATA_UUID16_ALL) &&
		    data_len >= 2) {
			for (int i = 0; i + 1 < data_len; i += 2) {
				uint16_t uuid = sys_get_le16(&ad->data[i]);
				if (uuid == BT_UUID_HIDS_VAL) {
					is_hogp = true;
				}
			}
		}

		/* Extract name if present */
		if (type == BT_DATA_NAME_COMPLETE || type == BT_DATA_NAME_SHORTENED) {
			int copy_len = data_len < 63 ? data_len : 63;
			memcpy(name, ad->data, copy_len);
			name[copy_len] = 0;
		}

		net_buf_simple_pull(ad, data_len);
	}

	if (is_hogp) {
		printk("FOUND TARGET: %s at %s (RSSI %d)\n", name, addr_str, info->rssi);

		if (default_conn) {
			return;
		}

		/* Stop scan and connect */
		int err = bt_le_scan_stop();
		if (err) {
			printk("Scan stop failed (err %d)\n", err);
		} else {
			printk("Scan stopped, connecting...\n");
			struct bt_conn_le_create_param create_param = {
				.options = BT_CONN_LE_OPT_NONE,
				.interval = BT_GAP_INIT_CONN_INT_MIN,
				.window = BT_GAP_INIT_CONN_INT_MIN,
				.timeout = 100,
			};
			err = bt_conn_le_create(info->addr,
				&create_param, BT_LE_CONN_PARAM_DEFAULT, &default_conn);
			if (err) {
				printk("Connection failed (err %d)\n", err);
				if (default_conn) {
					bt_conn_unref(default_conn);
					default_conn = NULL;
				}
				bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
			} else {
				printk("Connection initiated\n");
			}
		}
	}
}

static struct bt_le_scan_cb scan_cb = {
	.recv = device_found,
};

static void connected(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	if (err) {
		printk("Failed to connect to %s (err 0x%02x)\n", addr, err);
		if (default_conn) {
			bt_conn_unref(default_conn);
			default_conn = NULL;
		}
		bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
		return;
	}

	printk("CONNECTED to %s\n", addr);
	default_conn = conn;

#if IS_ENABLED(CONFIG_BT_SMP)
	/* Delay security request by 100ms to let peer settle */
	printk("Waiting 100ms before security request...\n");
	k_sleep(K_MSEC(100));
	printk("Requesting security (pairing)...\n");
	int sec_err = bt_conn_set_security(conn, BT_SECURITY_L2);
	if (sec_err) {
		printk("Security request failed (err %d)\n", sec_err);
	}
#endif
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];
	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("DISCONNECTED from %s (reason 0x%02x)\n", addr, reason);
	if (default_conn == conn) {
		bt_conn_unref(default_conn);
		default_conn = NULL;
	}
	/* Wait 10s before retry to avoid SMP "Repeated Attempts" (0x09) */
	printk("Waiting 10s before retry (avoid Repeated Attempts)...\n");
	k_sleep(K_SECONDS(10));
	printk("Restarting scan...\n");
	bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
}

static struct bt_conn_cb conn_cb = {
	.connected = connected,
	.disconnected = disconnected,
#if IS_ENABLED(CONFIG_BT_SMP)
	.security_changed = security_changed,
#endif
};

int main(void)
{
	int err;

	printk("=== central_min connect+pair test ===\n");
	k_msleep(500);

#if IS_ENABLED(CONFIG_BT_SMP)
	/* Explicitly initialize PSA Crypto before bt_enable()
	 * (PSA_CRYPTO_SYS_INIT=n so it's not done automatically)
	 */
	printk("Initializing PSA Crypto...\n");
	psa_status_t status = psa_crypto_init();
	if (status != PSA_SUCCESS) {
		printk("psa_crypto_init failed: %d\n", (int)status);
		while (1) {
			led_set(RED_LED_PIN, 1);
			k_msleep(500);
			led_set(RED_LED_PIN, 0);
			k_msleep(500);
		}
	}
	printk("PSA Crypto initialized\n");
#endif

	err = bt_enable(NULL);
	if (err) {
		while (1) {
			printk("Bluetooth init failed (err %d)\n", err);
			k_msleep(1000);
		}
	}
	printk("Bluetooth initialized\n");

	k_msleep(500);

#if IS_ENABLED(CONFIG_BT_SMP)
	err = bt_conn_auth_cb_register(&auth_cb);
	if (err) {
		printk("Auth cb register failed (err %d)\n", err);
	}

	err = bt_conn_auth_info_cb_register(&auth_info_cb);
	if (err) {
		printk("Auth info cb register failed (err %d)\n", err);
	}

	printk("Auth callbacks registered\n");
#endif

	/* Test bt_rand() to check if random number generation works */
#if IS_ENABLED(CONFIG_BT_SMP)
	{
		uint8_t rand_buf[16];
		int rand_err = bt_rand(rand_buf, sizeof(rand_buf));
		if (rand_err) {
			printk("bt_rand() FAILED (err %d)\n", rand_err);
		} else {
			printk("bt_rand() OK: %02x %02x %02x %02x ...\n",
			       rand_buf[0], rand_buf[1], rand_buf[2], rand_buf[3]);
		}
	}
#endif

	bt_le_scan_cb_register(&scan_cb);
	bt_conn_cb_register(&conn_cb);

	err = bt_le_scan_start(BT_LE_SCAN_ACTIVE, NULL);
	if (err) {
		while (1) {
			printk("Scan start failed (err %d)\n", err);
			k_msleep(1000);
		}
	}
	printk("Active scan started, looking for HOGP devices...\n");
	printk("SMP=%d\n", IS_ENABLED(CONFIG_BT_SMP));

	while (1) {
		k_msleep(5000);
	}
	return 0;
}
