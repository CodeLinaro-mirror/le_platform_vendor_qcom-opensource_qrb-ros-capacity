/* Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc header **/

#ifndef __QTI_QRC_H
#define __QTI_QRC_H

#include <limits>
#include <vector>
#include <string>
#include <cstring>
#include <sstream>
#include <iostream>
#include <fstream>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>

using std::fstream;
using std::ostream;
using std::iostream;

//#define QRC_DEV "/dev/qrc"

int qrc_open(void);
size_t qrc_write (int fd, const uint8_t *data, size_t size);
void qrc_close(int fd);
/*!
 * Class that provides a QRC interface.
 */
class Qrc {
public:
    Qrc ();

    /*! Destructor */
    virtual ~Qrc ();

    /*!
     * Opens the qrc port as long as the port is set and the port isn't
     * already open.
     */
    void open ();

    /*! Gets the open status of the qrc port.
     *
     * \return Returns true if the port is open, false otherwise.
     */
    bool isOpen () const;

    /*! Closes the qrc port. */
    void close ();

    size_t read (uint8_t *buffer, size_t size);
    size_t read (std::vector<uint8_t> &buffer, size_t size = 1);
    size_t read (std::string &buffer, size_t size = 1);
    std::string read (size_t size = 1);

    size_t write (const uint8_t *data, size_t size);
    size_t write (const std::vector<uint8_t> &data);
    size_t write (const std::string &data);

    size_t ioctl (int cmd);

private:
    // Disable copy constructors
    Qrc(const Qrc&);
    Qrc& operator=(const Qrc&);

    // file descriptor
    //fstream fd_({"/dev/qrc"}, ios::out | ios::in);
    fstream fd_;
    int fileDescriptor;
    bool initialized = false;

    // Read common function
    size_t read_ (uint8_t *buffer, size_t size);

    // Write common function
    size_t write_ (const uint8_t *data, size_t length);

    size_t ioctl_ (int cmd);
};
#endif