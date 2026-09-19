#include <zephyr/kernel.h>

int main(void)
{
	/* No printk - test USBD init power only */
	while (1) {
		k_sleep(K_SECONDS(1));
	}
	return 0;
}
