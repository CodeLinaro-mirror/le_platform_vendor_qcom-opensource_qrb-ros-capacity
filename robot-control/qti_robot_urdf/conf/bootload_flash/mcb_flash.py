# Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

'''
    Usage: $ python mcb_flash.py [<firmware path>:boot]
    example:
    1) flash
        $ python mcb_flash.py  /data/firmware.bin
    2) boot
        $ python mcb_flash.py  boot
'''
from __future__ import print_function
import  sys, os, math, platform, fcntl, time

try:
    from xmodem import XMODEM
except ImportError:
    raise("Error: xmodem library not installed!")

chunks_sent = 0

def workflow():
    def getc(size, timeout=1):
        #return port.read(size) or None
        return os.read(port,size)

    def putc(data, timeout=1):
        global chunks_sent
        if len(data) > 128:
            chunks_sent = chunks_sent + 1
            print("\rSent {}/{} chunks.".format(chunks_sent, n_chunks), end='')
        #return port.write(data)
        return os.write(port,data)

    def reset_mcb() :
        print("reset MCB to bootloader mode")
        magic =  (ord('q') << 8 ) + 2
        fcntl.ioctl(port, magic, 0)

    def clean_qrc() :
        print("clean qrc buffer")
        magic =  (ord('q') << 8 ) + 1
        fcntl.ioctl(port, magic, 0)
    def clean_serial() :
        print("clean serial buffer")
        now = time.time()
        while True:
            ser_data = os.read(port,30)
            if 'aaaaaa' in ser_data:
                print("Cleaned the serial buff")
                break

            delta  = time.time() - now
            if delta > 10:
                reset_mcb()
                now = time.time()


    def flash_bin():
        os.write(port,b'1')
        print("Waiting for Xmodem handshake...")
        while True:
            #ser_data = port.read(1)
            ser_data = os.read(port,1)
            if ser_data == 'C':
                print("Xmodem protocol begin")
                break
            else:
                # print("discard junk msg <{}>".format(ser_data))
                continue
        if modem.send(binary_stream):
            print('\n\nFlash done!\n')
        else:
            print('\n\nFlash failed!\n')

    ''' Task begin '''
    port = os.open("/dev/qrc", os.O_RDWR|os.O_CREAT)
    clean_qrc()
    reset_mcb()
    time.sleep(1)
    print("Waiting for MCU bootloader...")

    retry = 0
    while True:
        ''' MCU bootloader will keep sending 'a' '''
        ser_data = os.read(port,1)
        if ser_data == 'a':
            print("MCU detected...")
            break

        retry += 1
        if retry == 1 :
            print("Unexpected char <{}> received, retrying".format(ser_data))
        elif retry >= 4 :
            print("\n\nPlease run below command for clean serial rx_buff".format(ser_data))
            print("$ cat /dev/qrc ")
            print("if qrc output string 'aaaa',please try this script again\n\n\n")
            clean_serial()
            break
            #os.close(port)
            #exit()

    if cmd == "flash":
        binary_stream = open(fw_path, 'rb')
        file_stats = os.stat(fw_path)
        n_chunks = math.ceil(file_stats.st_size / 128)
        modem = XMODEM(getc, putc)
        flash_bin()

    elif cmd == "boot":
        print("Boot to system....\r\n")
        os.write(port,b'2')
    else :
        print("Unexpected error..")
    os.close(port)
    exit()

def usage_exit() :
    print("\n## Usage ##\npython mcb_flash.py  <firmware>")
    print("Example: $ python xmodem-uploader.py  /data/firmware.bin")
    exit()

if __name__ == '__main__':

    if len(sys.argv) > 2:
        usage_exit()

    if sys.argv[1] == "boot" :
        cmd = "boot"
    else :
        cmd = "flash"
        fw_path = sys.argv[1]

    print("====== INFO ======")
    print("HOST:     {}".format(platform.system()))
    print("Python:   {}".format(sys.version.split()[0]))
    print("Cmd:      {}".format(cmd))
    print("Firmware: {}\n".format(fw_path))

    workflow()
