cmd_/home/a/saps_robot/gs_usb_module/modules.order := {   echo /home/a/saps_robot/gs_usb_module/gs_usb.ko; :; } | awk '!x[$$0]++' - > /home/a/saps_robot/gs_usb_module/modules.order
