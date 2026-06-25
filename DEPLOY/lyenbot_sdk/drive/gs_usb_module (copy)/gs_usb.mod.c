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
	{ 0x543e8e03, "usb_anchor_urb" },
	{ 0x814e7be6, "usb_submit_urb" },
	{ 0x931f4cb0, "usb_free_urb" },
	{ 0xc4f0da12, "ktime_get_with_offset" },
	{ 0x862258db, "timecounter_init" },
	{ 0xffeedf6a, "delayed_work_timer_fn" },
	{ 0xc6f46339, "init_timer_key" },
	{ 0x2d3385d3, "system_wq" },
	{ 0xb2fcb56d, "queue_delayed_work_on" },
	{ 0xcb01e8e4, "napi_disable" },
	{ 0xe9249b1a, "close_candev" },
	{ 0x5accc057, "netdev_err" },
	{ 0xf544ede1, "usb_unanchor_urb" },
	{ 0x962c8ae1, "usb_kill_anchored_urbs" },
	{ 0x9fa7184a, "cancel_delayed_work_sync" },
	{ 0x5427eb5a, "netif_device_detach" },
	{ 0xbc3f2cb0, "timecounter_cyc2time" },
	{ 0x169908ce, "can_rx_offload_queue_timestamp" },
	{ 0x89c87baa, "can_rx_offload_queue_tail" },
	{ 0xab8a633f, "kfree_skb_reason" },
	{ 0x3edf8018, "can_dropped_invalid_skb" },
	{ 0x34db050b, "_raw_spin_lock_irqsave" },
	{ 0xd35cce70, "_raw_spin_unlock_irqrestore" },
	{ 0x8ef59cdc, "netdev_printk" },
	{ 0x9437f5a8, "can_put_echo_skb" },
	{ 0x37a0cba, "kfree" },
	{ 0xc4d5356a, "consume_skb" },
	{ 0x6047ede6, "can_fd_len2dlc" },
	{ 0x15ba50a6, "jiffies" },
	{ 0x56470118, "__warn_printk" },
	{ 0x5719f721, "can_free_echo_skb" },
	{ 0x87a21cb3, "__ubsan_handle_out_of_bounds" },
	{ 0xcbd4898c, "fortify_panic" },
	{ 0x54b1fac6, "__ubsan_handle_load_invalid_value" },
	{ 0x6f9e763b, "timecounter_read" },
	{ 0x8769894e, "unregister_candev" },
	{ 0x7846ca80, "can_rx_offload_del" },
	{ 0x521ff30, "free_candev" },
	{ 0x1b3f97e5, "alloc_canfd_skb" },
	{ 0xf12d9387, "can_fd_dlc2len" },
	{ 0xa4ec7e8f, "alloc_can_err_skb" },
	{ 0x7f3c348f, "can_rx_offload_irq_finish" },
	{ 0x240be9bc, "alloc_can_skb" },
	{ 0xd7f0c948, "can_rx_offload_get_echo_skb_queue_timestamp" },
	{ 0x10079397, "netif_tx_wake_queue" },
	{ 0x72c4a6b9, "can_rx_offload_get_echo_skb_queue_tail" },
	{ 0x3adc709e, "alloc_candev_mqs" },
	{ 0xd9a5ea54, "__init_waitqueue_head" },
	{ 0xaabc3737, "can_rx_offload_add_manual" },
	{ 0x5c8093dc, "register_candev" },
	{ 0xe2d5255a, "strcmp" },
	{ 0x4985390f, "_dev_info" },
	{ 0x93c7edeb, "usb_find_common_endpoints" },
	{ 0xec3a8035, "can_change_mtu" },
	{ 0xbdfb6dbb, "__fentry__" },
	{ 0x805f3047, "usb_register_driver" },
	{ 0x5b8239ca, "__x86_return_thunk" },
	{ 0xf3c6deab, "usb_control_msg_send" },
	{ 0xf0fdf6cb, "__stack_chk_fail" },
	{ 0xd6e7f899, "usb_control_msg_recv" },
	{ 0xb16fd89a, "ethtool_op_get_ts_info" },
	{ 0x1b0e869, "can_ethtool_op_get_ts_info_hwts" },
	{ 0x410f3117, "can_eth_ioctl_hwts" },
	{ 0x1b0ebd59, "netdev_info" },
	{ 0x3cf0639e, "usb_deregister" },
	{ 0xe46021ca, "_raw_spin_unlock_bh" },
	{ 0xc3690fc, "_raw_spin_lock_bh" },
	{ 0xceb19f3e, "_dev_err" },
	{ 0xa248be7, "open_candev" },
	{ 0x73b784d0, "can_rx_offload_enable" },
	{ 0x57f427e2, "usb_alloc_urb" },
	{ 0x73776b79, "module_layout" },
};

MODULE_INFO(depends, "can-dev");

MODULE_ALIAS("usb:v1D50p606Fd*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v1209p2323d*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v1CD2p606Fd*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v16D0p10B8d*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v16D0p0F30d*dc*dsc*dp*ic*isc*ip*in00*");

MODULE_INFO(srcversion, "713BF8305106D974C76A956");
