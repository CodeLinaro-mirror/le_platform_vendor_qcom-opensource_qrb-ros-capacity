# Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

#!/usr/bin/python
# -*- coding: UTF-8 -*-

import os, sys, termios,fcntl

fd = open('/dev/qrc','rw')

print ord('q')

print "ioctl reset \n "

magic =  (ord('q') << 8 ) + 2

print magic

fcntl.ioctl(fd, magic, 0)

# close fd
fd.close()
print "fd close!!"
