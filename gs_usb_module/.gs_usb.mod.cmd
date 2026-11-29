cmd_/home/a/saps_robot/gs_usb_module/gs_usb.mod := printf '%s\n'   gs_usb.o | awk '!x[$$0]++ { print("/home/a/saps_robot/gs_usb_module/"$$0) }' > /home/a/saps_robot/gs_usb_module/gs_usb.mod
