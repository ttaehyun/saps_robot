#include <linux/module.h>
#define INCLUDE_VERMAGIC
#include <linux/build-salt.h>
#include <linux/elfnote-lto.h>
#include <linux/vermagic.h>
#include <linux/compiler.h>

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

#ifdef CONFIG_RETPOLINE
MODULE_INFO(retpoline, "Y");
#endif

static const struct modversion_info ____versions[]
__used __section("__versions") = {
	{ 0x5063314d, "module_layout" },
	{ 0x166e0d9d, "can_change_mtu" },
	{ 0x682c72de, "usb_deregister" },
	{ 0xc4a5ff75, "usb_register_driver" },
	{ 0xaed7df2b, "can_free_echo_skb" },
	{ 0xa8d1e665, "consume_skb" },
	{ 0x8d0c4acc, "can_put_echo_skb" },
	{ 0x4829a47e, "memcpy" },
	{ 0xf07e3227, "kfree_skb_reason" },
	{ 0x3ea1b6e4, "__stack_chk_fail" },
	{ 0xc013e64d, "alloc_can_skb" },
	{ 0xafbfb812, "netif_rx" },
	{ 0xb416f648, "alloc_can_err_skb" },
	{ 0xd7a8c9be, "netif_tx_wake_queue" },
	{ 0x377a23b2, "can_get_echo_skb" },
	{ 0xd35cce70, "_raw_spin_unlock_irqrestore" },
	{ 0x34db050b, "_raw_spin_lock_irqsave" },
	{ 0x9847e728, "usb_unanchor_urb" },
	{ 0xaef81b25, "netdev_err" },
	{ 0x4e1e45c8, "netif_device_detach" },
	{ 0xdebe6268, "usb_alloc_urb" },
	{ 0x1601aac2, "usb_free_urb" },
	{ 0x3334d841, "usb_submit_urb" },
	{ 0x8eae049e, "usb_anchor_urb" },
	{ 0xb5a2b603, "usb_alloc_coherent" },
	{ 0x4e6583fa, "open_candev" },
	{ 0x1d9c427c, "netdev_warn" },
	{ 0x282705fb, "close_candev" },
	{ 0x31909811, "cpu_hwcap_keys" },
	{ 0x14b89635, "arm64_const_caps_ready" },
	{ 0xcb76c44f, "register_candev" },
	{ 0xe9a44ef3, "alloc_candev_mqs" },
	{ 0x145c1be9, "free_candev" },
	{ 0x962c8ae1, "usb_kill_anchored_urbs" },
	{ 0xfa11939f, "unregister_candev" },
	{ 0x6881d240, "_dev_info" },
	{ 0x50c67cf3, "netdev_info" },
	{ 0x4917a652, "usb_free_coherent" },
	{ 0xd9a5ea54, "__init_waitqueue_head" },
	{ 0xdcb764ad, "memset" },
	{ 0x6188fcf, "_dev_err" },
	{ 0x37a0cba, "kfree" },
	{ 0x8be1b29e, "usb_control_msg" },
	{ 0x8ae37978, "kmem_cache_alloc_trace" },
	{ 0x615eab9d, "kmalloc_caches" },
	{ 0x1fdc7df2, "_mcount" },
};

MODULE_INFO(depends, "can-dev");

MODULE_ALIAS("usb:v1D50p606Fd*dc*dsc*dp*ic*isc*ip*in00*");
MODULE_ALIAS("usb:v1209p2323d*dc*dsc*dp*ic*isc*ip*in00*");
