#include <linux/module.h>
#define INCLUDE_VERMAGIC
#include <linux/build-salt.h>
#include <linux/elfnote-lto.h>
#include <linux/export-internal.h>
#include <linux/vermagic.h>
#include <linux/compiler.h>

#ifdef CONFIG_UNWINDER_ORC
#include <asm/orc_header.h>
ORC_HEADER;
#endif

BUILD_SALT;
BUILD_LTO_INFO;

MODULE_INFO(vermagic, VERMAGIC_STRING);
MODULE_INFO(name, KBUILD_MODNAME);

__visible struct module __this_module
__section(".gnu.linkonce.this_module") = {
	.name = KBUILD_MODNAME,
	.init = init_module,
#ifdef CONFIG_MODULE_UNLOAD
	.exit = cleanup_module,
#endif
	.arch = MODULE_ARCH_INIT,
};

#ifdef CONFIG_MITIGATION_RETPOLINE
MODULE_INFO(retpoline, "Y");
#endif



static const struct modversion_info ____versions[]
__used __section("__versions") = {
	{ 0xeb233a45, "__kmalloc" },
	{ 0x260eb7ba, "usb_anchor_urb" },
	{ 0x3173741f, "usb_submit_urb" },
	{ 0x6fe8a202, "usb_free_urb" },
	{ 0xc4f0da12, "ktime_get_with_offset" },
	{ 0x862258db, "timecounter_init" },
	{ 0xffeedf6a, "delayed_work_timer_fn" },
	{ 0xc6f46339, "init_timer_key" },
	{ 0x2d3385d3, "system_wq" },
	{ 0xb2fcb56d, "queue_delayed_work_on" },
	{ 0xc68f9172, "napi_disable" },
	{ 0x8f37b013, "close_candev" },
	{ 0x69c5ccd1, "netdev_err" },
	{ 0xe872e9e3, "usb_unanchor_urb" },
	{ 0x962c8ae1, "usb_kill_anchored_urbs" },
	{ 0x9fa7184a, "cancel_delayed_work_sync" },
	{ 0xb003bac9, "netif_device_detach" },
	{ 0xbc3f2cb0, "timecounter_cyc2time" },
	{ 0xcb7c8082, "can_rx_offload_queue_timestamp" },
	{ 0x9e86dc97, "can_rx_offload_queue_tail" },
	{ 0x49f25e24, "kfree_skb_reason" },
	{ 0x5dd18d31, "can_dropped_invalid_skb" },
	{ 0x34db050b, "_raw_spin_lock_irqsave" },
	{ 0xd35cce70, "_raw_spin_unlock_irqrestore" },
	{ 0xaa61c70b, "netdev_printk" },
	{ 0x5ecc9053, "can_put_echo_skb" },
	{ 0x37a0cba, "kfree" },
	{ 0x5f6e968b, "consume_skb" },
	{ 0x6047ede6, "can_fd_len2dlc" },
	{ 0x15ba50a6, "jiffies" },
	{ 0x56470118, "__warn_printk" },
	{ 0xcd444239, "can_free_echo_skb" },
	{ 0x87a21cb3, "__ubsan_handle_out_of_bounds" },
	{ 0xcbd4898c, "fortify_panic" },
	{ 0x54b1fac6, "__ubsan_handle_load_invalid_value" },
	{ 0x6f9e763b, "timecounter_read" },
	{ 0x7e0060fe, "unregister_candev" },
	{ 0xb553581, "can_rx_offload_del" },
	{ 0x5a91fd5, "free_candev" },
	{ 0xf8cf96db, "alloc_canfd_skb" },
	{ 0xf12d9387, "can_fd_dlc2len" },
	{ 0x6bab786a, "alloc_can_err_skb" },
	{ 0x42fa694c, "can_rx_offload_irq_finish" },
	{ 0x5453028d, "alloc_can_skb" },
	{ 0xb49edcf, "can_rx_offload_get_echo_skb_queue_timestamp" },
	{ 0x41d8ec94, "netif_tx_wake_queue" },
	{ 0x741a4b3e, "can_rx_offload_get_echo_skb_queue_tail" },
	{ 0x4b7a5a7d, "alloc_candev_mqs" },
	{ 0xd9a5ea54, "__init_waitqueue_head" },
	{ 0x437f5541, "can_rx_offload_add_manual" },
	{ 0x717fb518, "register_candev" },
	{ 0xe2d5255a, "strcmp" },
	{ 0xf1e7991b, "_dev_info" },
	{ 0x93c7edeb, "usb_find_common_endpoints" },
	{ 0x95d79dde, "can_change_mtu" },
	{ 0xbdfb6dbb, "__fentry__" },
	{ 0xfa0bde56, "usb_register_driver" },
	{ 0x5b8239ca, "__x86_return_thunk" },
	{ 0x6a3a2949, "usb_control_msg_send" },
	{ 0xf0fdf6cb, "__stack_chk_fail" },
	{ 0xc2cc2ec8, "usb_control_msg_recv" },
	{ 0x9c13b83a, "ethtool_op_get_ts_info" },
	{ 0x2d90f70f, "can_ethtool_op_get_ts_info_hwts" },
	{ 0xaaa9620c, "can_eth_ioctl_hwts" },
	{ 0xde600113, "netdev_info" },
	{ 0xf61f6a42, "usb_deregister" },
	{ 0xe46021ca, "_raw_spin_unlock_bh" },
	{ 0xc3690fc, "_raw_spin_lock_bh" },
	{ 0x22efd784, "_dev_err" },
	{ 0x2ebb3fce, "open_candev" },
	{ 0x89bafa31, "can_rx_offload_enable" },
	{ 0xe859704b, "usb_alloc_urb" },
	{ 0x907364e, "module_layout" },
};

MODULE_INFO(depends, "can-dev");

MODULE_ALIAS("usb:v1D50p606Fd*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v1209p2323d*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v1CD2p606Fd*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v16D0p10B8d*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v16D0p0F30d*dc*dsc*dp*ic*isc*ip*in00*");

MODULE_INFO(srcversion, "713BF8305106D974C76A956");
