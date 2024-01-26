/* Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc interface **/

#include "qti_qrc.h"
#include <unistd.h>

using std::invalid_argument;
using std::min;
using std::numeric_limits;
using std::vector;
using std::size_t;
using std::string;
using std::cout;
using std::fstream;
using std::ostream;
using std::ios;

int qrc_open(void)
{
   int fileDescriptor = open( "/dev/qrc", O_RDWR|O_NONBLOCK);

    if(fileDescriptor<0)
    {
        cout << "Error open qrc file desc\n";
    }

    //icntl(fileDescriptor, F_SETFL, ( fcntl( fileDescriptor, F_GETFL, 0 ) | O_NONBLOCK ) );

    return fileDescriptor;
}

size_t qrc_write (int fd, const uint8_t *data, size_t size)
{
    return write(fd,data, size);
}

size_t qrc_read (int fd, char *data, size_t size)
{
    return read(fd, data, size);
}

size_t qrc_ioctl (int fd, int cmd)
{
    return ioctl(fd, cmd);
}

void qrc_close(int fd)
{
    close(fd);
}

Qrc::Qrc ()
{

}

Qrc::~Qrc ()
{

}

void Qrc::open ()
{
    fileDescriptor = qrc_open();
    initialized = true;
}

void Qrc::close ()
{
    qrc_close(fileDescriptor);
    initialized = false;
}

bool Qrc::isOpen () const
{
    return fd_.is_open();
}

size_t Qrc::read_ (uint8_t *buffer, size_t size)
{
    return qrc_read(fileDescriptor,(char *)buffer,size);
}

size_t Qrc::read (uint8_t *buffer, size_t size)
{
    return this->read_(buffer, size);
}

size_t Qrc::read (std::vector<uint8_t> &buffer, size_t size)
{
    uint8_t *buffer_ = new uint8_t[size];
    size_t bytes_read = 0;

    try
    {
        bytes_read = this->read_(buffer_, size);
    }

    catch (const std::exception &e)
    {
        delete[] buffer_;
        throw;
    }

    buffer.insert (buffer.end (), buffer_, buffer_+bytes_read);
    delete[] buffer_;

    return bytes_read;
}

size_t Qrc::read (std::string &buffer, size_t size)
{
    uint8_t *buffer_ = new uint8_t[size];
    size_t bytes_read = 0;

    try
    {
        bytes_read = this->read_(buffer_, size);
    }

    catch (const std::exception &e)
    {
        delete[] buffer_;
        throw;
    }

    buffer.append (reinterpret_cast<const char*>(buffer_), bytes_read);
    delete[] buffer_;

    return bytes_read;
}

string Qrc::read (size_t size)
{
    std::string buffer;
    this->read(buffer, size);

    return buffer;
}

size_t Qrc::write (const string &data)
{
    return this->write_ (reinterpret_cast<const uint8_t*>(data.c_str()),
                       data.length());
}

size_t Qrc::write (const std::vector<uint8_t> &data)
{
    return this->write_ (&data[0], data.size());
}

size_t Qrc::write (const uint8_t *data, size_t size)
{
    return this->write_(data, size);
}

size_t Qrc::write_ (const uint8_t *data, size_t length)
{
    //write(fileDescriptor,(const void*)data, length);
    qrc_write(fileDescriptor,data,length);

    return length;
}

size_t Qrc::ioctl_ (int cmd)
{
    return qrc_ioctl(fileDescriptor, cmd);
}

size_t Qrc::ioctl (int cmd)
{
    return this->ioctl_(cmd);
}