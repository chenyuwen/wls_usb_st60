obj-m += wls_usb_st60.o

all:
	make -C /lib/modules/$(shell uname -r)/build/ M=$(PWD) modules
clean:
	make -C /lib/modules/$(shell uname -r)/build/ M=$(PWD) clean
	rm -rf *\.o
	rm -rf \.*\.d
	rm -rf \.*\.cmd

