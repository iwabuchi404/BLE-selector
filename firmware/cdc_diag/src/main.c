/* CDC送受信診断: heartbeat TX + 受信エコー (サンプル非依存の最小USBD初期化) */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(cdc_diag, LOG_LEVEL_INF);

static const struct device *const cdc_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

USBD_DEVICE_DEFINE(diag_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)), 0x2FE3, 0x0001);
USBD_DESC_LANG_DEFINE(diag_lang);
USBD_DESC_MANUFACTURER_DEFINE(diag_mfr, "BLE-selector");
USBD_DESC_PRODUCT_DEFINE(diag_product, "CDC diag");
USBD_DESC_CONFIG_DEFINE(diag_fs_cfg_desc, "FS Configuration");
USBD_CONFIGURATION_DEFINE(diag_fs_config, USB_SCD_SELF_POWERED, 125, &diag_fs_cfg_desc);

K_SEM_DEFINE(dtr_sem, 0, 1);

static void msg_cb(struct usbd_context *const ctx, const struct usbd_msg *msg)
{
	ARG_UNUSED(ctx);
	if (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE) {
		uint32_t dtr = 0U;

		uart_line_ctrl_get(msg->dev, UART_LINE_CTRL_DTR, &dtr);
		if (dtr) {
			k_sem_give(&dtr_sem);
		}
	}
}

static int usb_init(void)
{
	int err;

	err = usbd_add_descriptor(&diag_usbd, &diag_lang);
	if (err) {
		return err;
	}
	err = usbd_add_descriptor(&diag_usbd, &diag_mfr);
	if (err) {
		return err;
	}
	err = usbd_add_descriptor(&diag_usbd, &diag_product);
	if (err) {
		return err;
	}
	err = usbd_add_configuration(&diag_usbd, USBD_SPEED_FS, &diag_fs_config);
	if (err) {
		return err;
	}
	err = usbd_register_all_classes(&diag_usbd, USBD_SPEED_FS, 1, NULL);
	if (err) {
		return err;
	}
	usbd_device_set_code_triple(&diag_usbd, USBD_SPEED_FS,
				    USB_BCC_MISCELLANEOUS, 0x02, 0x01);
	err = usbd_msg_register_cb(&diag_usbd, msg_cb);
	if (err) {
		return err;
	}
	return usbd_init(&diag_usbd);
}

int main(void)
{
	uint32_t dtr = 0;
	int n = 0;
	uint8_t c;

	LOG_INF("cdc_diag boot");
	if (usb_init()) {
		LOG_ERR("usb init failed");
		return 0;
	}
	if (!usbd_can_detect_vbus(&diag_usbd)) {
		if (usbd_enable(&diag_usbd)) {
			LOG_ERR("usbd_enable failed");
			return 0;
		}
	}
	LOG_INF("usb enabled, waiting for DTR");
	k_sem_take(&dtr_sem, K_FOREVER);
	LOG_INF("DTR set, start echo");

	while (1) {
		/* heartbeat TX (無条件送信。DTRゲートなしで検証) */
		{
			char msg[16];
			int len = snprintk(msg, sizeof(msg), "beat %d\r\n", n++);
			for (int i = 0; i < len; i++) {
				uart_poll_out(cdc_dev, msg[i]);
			}
		}
		/* 受信があれば1文字エコー (polling, 割り込み不使用) */
		if (uart_poll_in(cdc_dev, &c) == 0) {
			uart_poll_out(cdc_dev, c);
		}
		k_msleep(1000);
	}
	return 0;
}
