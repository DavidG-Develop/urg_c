/*!
  \file
  \brief 通信の処理

  \author Satofumi KAMIMURA

  $Id: urg_connection.c,v 0caa22c18f6b 2010/12/30 03:36:32 Satofumi $
*/

#include "urg_c/urg_connection.h"
#include <stddef.h>


int connection_open_options(urg_connection_t *connection,
    urg_connection_type_t type, const char *device, long value, const urg_io_options_t *options)
{
    connection->type = type;
    connection->serial.fd = -1;
    connection->tcpclient.sock_desc = -1;
    urg_io_init(&connection->io, options);
    if (type == URG_SERIAL) {
        return serial_open_options(&connection->serial, device, value, &connection->io);
    }
    if (type == URG_ETHERNET) {
        return tcpclient_open_options(&connection->tcpclient, device, (int)value, &connection->io);
    }
    return -1;
}

int connection_open(urg_connection_t *connection, urg_connection_type_t type,
    const char *device, long value)
{
    return connection_open_options(connection, type, device, value, NULL);
}


void connection_close(urg_connection_t *connection)
{
    switch (connection->type) {
    case URG_SERIAL:
        serial_close(&connection->serial);
        break;

    case URG_ETHERNET:
        tcpclient_close(&connection->tcpclient);
        break;
    }
}


int connection_set_baudrate(urg_connection_t *connection, long baudrate)
{
    int ret = -1;

    switch (connection->type) {
    case URG_SERIAL:
        ret = serial_set_baudrate(&connection->serial, baudrate);
        break;

    case URG_ETHERNET:
        ret = 0;
        break;
    }

    return ret;
}


int connection_write(urg_connection_t *connection,
                     const char *data, int size)
{
    switch (connection->type) {
    case URG_SERIAL:
        return serial_write(&connection->serial, data, size);
        break;
    case URG_ETHERNET:
        return tcpclient_write(&connection->tcpclient, data, size);
        break;
    }
    return -1;
}


int connection_read(urg_connection_t *connection,
                    char *data, int max_size, int timeout)
{
    switch (connection->type) {
    case URG_SERIAL:
        return serial_read(&connection->serial, data, max_size, timeout);
        break;
    case URG_ETHERNET:
        return tcpclient_read(&connection->tcpclient, data, max_size, timeout);
        break;
    }
    return -1;
}


int connection_readline(urg_connection_t *connection,
                        char *data, int max_size, int timeout)
{
    switch (connection->type) {
    case URG_SERIAL:
        return serial_readline(&connection->serial, data, max_size, timeout);
        break;
    case URG_ETHERNET:
        return tcpclient_readline(&connection->tcpclient,
                                  data, max_size, timeout);
        break;
    }
    return -1;
}
