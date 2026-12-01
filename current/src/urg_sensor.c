/*!
  \brief URG センサ制御

  \author Satofumi KAMIMURA

  $Id: urg_sensor.c,v 66816edea765 2011/05/03 06:53:52 satofumi $

  \todo Mx 計測中に他の Mx コマンドを送信したときに、適切に動作するようにする
*/

#include "urg_c/urg_sensor.h"
#include "urg_c/urg_errno.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>
#include <ctype.h>

#if defined(URG_MSC)
#define snprintf _snprintf
#endif


enum {
    URG_FALSE = 0,
    URG_TRUE = 1,

    BUFFER_SIZE = 64 + 2 + 6,

    EXPECTED_END = -1,

    RECEIVE_DATA_TIMEOUT,
    RECEIVE_DATA_COMPLETE,      /*!< データを正常に受信 */

    PP_RESPONSE_LINES = 10,
    VV_RESPONSE_LINES = 7,
    II_RESPONSE_LINES = 9,

    MAX_TIMEOUT = 140,
};


static const char NOT_CONNECTED_MESSAGE[] = "not connected.";
static const char RECEIVE_ERROR_MESSAGE[] = "receive error.";


//! チェックサムの計算
static char scip_checksum(const char buffer[], int size)
{
    unsigned char sum = 0x00;
    int i;

    for (i = 0; i < size; ++i) {
        sum += buffer[i];
    }

    // 計算の意味は SCIP 仕様書を参照のこと
    return (sum & 0x3f) + 0x30;
}


static int set_errno_and_return(urg_t *urg, int urg_errno)
{
    urg->last_errno = urg_errno;
    return urg_errno;
}


// 受信した応答の行数を返す
static int io_error(urg_t *urg)
{
    int e = urg->connection.io.last_errno;
    if (!e) { e = errno; }
    if (e == ETIMEDOUT || e == ECANCELED) {
        return set_errno_and_return(urg, URG_NO_RESPONSE);
    }
    if (e == EPROTO || e == EMSGSIZE) {
        return set_errno_and_return(urg, URG_INVALID_RESPONSE);
    }
    return set_errno_and_return(urg, URG_RECEIVE_ERROR);
}

static int scip_response(urg_t *urg, const char *command,
    const int expected_ret[], int timeout, char *receive_buffer, int capacity)
{
    char buffer[BUFFER_SIZE];
    int used = 0;
    int line = 0;
    int result = URG_SENSOR_ERROR;
    int write_size = (int)strlen(command);
    urg_io_begin(&urg->connection.io, timeout);
    if (receive_buffer && capacity > 0) { memset(receive_buffer, 0, capacity); }
    if (connection_write(&urg->connection, command, write_size) != write_size) {
        return set_errno_and_return(urg, URG_SEND_ERROR);
    }
    for (line = 0; line < 128; ++line) {
        int n = connection_readline(&urg->connection, buffer, sizeof(buffer), timeout);
        if (n < 0) { return io_error(urg); }
        if (line == 0) {
            if (n != write_size - 1 || memcmp(buffer, command, n)) {
                return set_errno_and_return(urg, URG_INVALID_RESPONSE);
            }
        } else {
            if (n && !(line == 1 && n == 1 && (buffer[0] == 'E' || buffer[0] == '0') && !strcmp(command, "QT\n")) && (n < 2 ||
                (buffer[n - 1] != scip_checksum(buffer, n - 1) &&
                 (buffer[n - 2] != ';' || buffer[n - 1] != scip_checksum(buffer, n - 2))))) {
                return set_errno_and_return(urg, URG_CHECKSUM_ERROR);
            }
            if (receive_buffer) {
                if (n + 1 > capacity - used) {
                    return set_errno_and_return(urg, URG_RECEIVE_ERROR);
                }
                memcpy(receive_buffer + used, buffer, n + 1);
                used += n + 1;
            }
        }
        if (line == 1) {
            int i;
            int status;
            if (n == 1) { result = 0; } /* SCIP1 negotiation only */
            else if (n != 3) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            else {
                memcpy(urg->last_status, buffer, 2);
                urg->last_status[2] = '\0';
                /* Status codes can contain hexadecimal letters (e.g. 0E). */
                status = -1;
                if (isdigit((unsigned char)buffer[0]) && isdigit((unsigned char)buffer[1])) {
                    status = (buffer[0] - '0') * 10 + buffer[1] - '0';
                }
                for (i = 0; expected_ret[i] != EXPECTED_END; ++i) {
                    if (status == expected_ret[i]) { result = 0; break; }
                }
            }
        }
        if (!n) {
            return result < 0 ? set_errno_and_return(urg, result) : line;
        }
    }
    return set_errno_and_return(urg, URG_INVALID_RESPONSE);
}

static int change_sensor_baudrate(urg_t *urg,
                                  long current_baudrate, long next_baudrate)
{
    enum { SS_COMMAND_SIZE = 10 };
    char buffer[SS_COMMAND_SIZE];
    int ss_expected[] = { 0, 3, 4, EXPECTED_END };
    int ret;

    if (current_baudrate == next_baudrate) {
        // 現在のボーレートと設定するボーレートが一緒ならば、戻る
        return set_errno_and_return(urg, URG_NO_ERROR);
    }

    // "SS" コマンドでボーレートを変更する
    snprintf(buffer, SS_COMMAND_SIZE, "SS%06ld\n", next_baudrate);
    ret = scip_response(urg, buffer, ss_expected, urg->timeout, NULL, 0);

    // 0F 応答のときは Ethernet 用のセンサとみなし、正常応答を返す
    if (ret == URG_SENSOR_ERROR && !strcmp(urg->last_status, "0F")) {
        return set_errno_and_return(urg, URG_NO_ERROR);
    }
    if (ret <= 0) {
        return set_errno_and_return(urg, URG_INVALID_PARAMETER);
    }

    // 正常応答ならば、ホスト側のボーレートを変更する
    ret = connection_set_baudrate(&urg->connection, next_baudrate);

    // センサ側の設定反映を待つために少しだけ待機する


    return set_errno_and_return(urg, ret);
}


// ボーレートを変更しながら接続する
static int connect_urg_device(urg_t *urg, long baudrate)
{
    long rates[] = {baudrate, 19200, 38400, 115200};
    int i;
    int ret = URG_NOT_DETECT_BAUDRATE_ERROR;
    for (i = 0; i < 4; ++i) {
        char response[8];
        const int expected[] = {0, EXPECTED_END};
        if (urg_io_check(&urg->connection.io) < 0 && errno == ECANCELED) { return io_error(urg); }
        if (connection_set_baudrate(&urg->connection, rates[i]) < 0) { continue; }
        ret = scip_response(urg, "QT\n", expected, urg->timeout, response, sizeof(response));
        if (ret > 0 && (!strcmp(response, "E") || !strcmp(response, "0"))) {
            ret = scip_response(urg, "SCIP2.0\n", expected, urg->timeout, NULL, 0);
        } else if (ret == URG_SENSOR_ERROR && !strcmp(urg->last_status, "0E")) {
            ret = scip_response(urg, "TM2\n", expected, urg->timeout, NULL, 0);
        }
        if (ret > 0) { return change_sensor_baudrate(urg, rates[i], baudrate); }
        if (ret == URG_INVALID_RESPONSE || ret == URG_CHECKSUM_ERROR) {
            ret = urg_recover_measurement(urg);
            if (ret == 0) { return change_sensor_baudrate(urg, rates[i], baudrate); }
        }
        if (urg->connection.type == URG_ETHERNET) { break; }
    }
    return ret < 0 ? ret : URG_NOT_DETECT_BAUDRATE_ERROR;
}

static int parse_pp_number(const char *text, int *value)
{
    char *end;
    long parsed;
    errno = 0;
    if (!isdigit((unsigned char)*text)) { return -1; }
    parsed = strtol(text, &end, 10);
    if (errno || parsed > INT_MAX || *end != ';') { return -1; }
    *value = (int)parsed;
    return 0;
}

// PP コマンドの応答を urg_t に格納する
static int receive_parameter(urg_t *urg)
{
    enum { RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 9, };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    int pp_expected[] = { 0, EXPECTED_END };
    unsigned short received_bits = 0x0000;
    char *p;
    int i;

    int ret = scip_response(urg, "PP\n", pp_expected, urg->timeout,
                            receive_buffer, RECEIVE_BUFFER_SIZE);
    if (ret < 0) {
        return ret;
    } else if (ret < PP_RESPONSE_LINES) {

        return set_errno_and_return(urg, URG_INVALID_RESPONSE);
    }

    p = receive_buffer;
    for (i = 0; i < (ret - 1); ++i) {

        if (!strncmp(p, "DMIN:", 5)) {
            if (parse_pp_number(p + 5, &urg->min_distance) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0001;

        } else if (!strncmp(p, "DMAX:", 5)) {
            if (parse_pp_number(p + 5, &urg->max_distance) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0002;

        } else if (!strncmp(p, "ARES:", 5)) {
            if (parse_pp_number(p + 5, &urg->area_resolution) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0004;

        } else if (!strncmp(p, "AMIN:", 5)) {
            if (parse_pp_number(p + 5, &urg->first_data_index) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0008;

        } else if (!strncmp(p, "AMAX:", 5)) {
            if (parse_pp_number(p + 5, &urg->last_data_index) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0010;

        } else if (!strncmp(p, "AFRT:", 5)) {
            if (parse_pp_number(p + 5, &urg->front_data_index) < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            received_bits |= 0x0020;

        } else if (!strncmp(p, "SCAN:", 5)) {
            int rpm;
            if (parse_pp_number(p + 5, &rpm) < 0 || rpm < 60 || rpm > 60000) {
                return set_errno_and_return(urg, URG_INVALID_RESPONSE);
            }
            // タイムアウト時間は、計測周期の 16 倍程度の値にする
            urg->scan_usec = 1000 * 1000 * 60 / rpm;
            /* The caller owns the timeout policy, independent of sensor metadata. */
            received_bits |= 0x0040;
        }
        p += strlen(p) + 1;
    }

    // 全てのパラメータを受信したか確認
    if (received_bits != 0x007f || urg->area_resolution < 1 || urg->area_resolution > 10000 ||
        urg->first_data_index < 0 || urg->last_data_index > 9999 ||
        urg->first_data_index >= urg->last_data_index || urg->front_data_index < 0 ||
        urg->front_data_index > urg->last_data_index || urg->min_distance < 0 ||
        urg->max_distance <= urg->min_distance) {
        return set_errno_and_return(urg, URG_RECEIVE_ERROR);
    }

    urg_set_scanning_parameter(urg,
                               urg->first_data_index - urg->front_data_index,
                               urg->last_data_index - urg->front_data_index,
                               1);

    return set_errno_and_return(urg, URG_NO_ERROR);
}


//! SCIP 文字列のデコード
long urg_scip_decode(const char data[], int size)
{
    unsigned long value = 0;
    int i;
    if (size < 1 || size > 4) { return -1; }
    for (i = 0; i < size; ++i) {
        unsigned char ch = (unsigned char)data[i];
        if (ch < 0x30 || ch > 0x6f) { return -1; }
        value = (value << 6) | (ch - 0x30);
    }
    return (long)value;
}

static int parse_parameter(const char *parameter, int size)
{
    char buffer[5];

    memcpy(buffer, parameter, size);
    buffer[size] = '\0';

    return strtol(buffer, NULL, 10);
}


static urg_measurement_type_t parse_distance_parameter(urg_t *urg,
                                                       const char echoback[])
{
    urg_measurement_type_t ret_type = URG_UNKNOWN;

    urg->received_range_data_byte = URG_COMMUNICATION_3_BYTE;
    if (echoback[1] == 'S') {
        urg->received_range_data_byte = URG_COMMUNICATION_2_BYTE;
        ret_type = URG_DISTANCE;

    } else if (echoback[1] == 'D') {
        if ((echoback[0] == 'G') || (echoback[0] == 'M')) {
            ret_type = URG_DISTANCE;
        } else if ((echoback[0] == 'H') || (echoback[0] == 'N')) {
            ret_type = URG_MULTIECHO;
        }
    } else if (echoback[1] == 'E') {
        if ((echoback[0] == 'G') || (echoback[0] == 'M')) {
            ret_type = URG_DISTANCE_INTENSITY;
        } else if ((echoback[0] == 'H') || (echoback[0] == 'N')) {
            ret_type = URG_MULTIECHO_INTENSITY;
        }
    } else {
        return URG_UNKNOWN;
    }

    {
        size_t i;
        for (i = 2; echoback[i]; ++i) {
            if (!isdigit((unsigned char)echoback[i])) { return URG_UNKNOWN; }
        }
    }
    // パラメータの格納
    urg->received_first_index = parse_parameter(&echoback[2], 4);
    urg->received_last_index = parse_parameter(&echoback[6], 4);
    urg->received_skip_step = parse_parameter(&echoback[10], 2);

    return ret_type;
}


static urg_measurement_type_t parse_distance_echoback(urg_t *urg,
                                                      const char echoback[])
{
    size_t line_length;
    urg_measurement_type_t ret_type = URG_UNKNOWN;

    if (!strcmp("QT", echoback)) {
        return URG_STOP;
    }

    line_length = strlen(echoback);
    if ((line_length == 12) &&
        ((echoback[0] == 'G') || (echoback[0] == 'H'))) {
        ret_type = parse_distance_parameter(urg, echoback);

    } else if ((line_length == 15) &&
               ((echoback[0] == 'M') || (echoback[0] == 'N'))) {
        ret_type = parse_distance_parameter(urg, echoback);
    }
    return ret_type;
}


static int receive_length_data(urg_t *urg, long length[], unsigned short intensity[],
    urg_measurement_type_t type, char buffer[])
{
    int beams = 0;
    int pending = 0;
    int echo = 0;
    const int each = urg->received_range_data_byte == URG_COMMUNICATION_2_BYTE ? 2 : 3;
    const int has_intensity = type == URG_DISTANCE_INTENSITY || type == URG_MULTIECHO_INTENSITY;
    const int multi = type == URG_MULTIECHO || type == URG_MULTIECHO_INTENSITY;
    const int stride = multi ? URG_MAX_ECHO : 1;
    const int value_size = each * (has_intensity ? 2 : 1);
    const int cluster = urg->received_skip_step ? urg->received_skip_step : 1;
    const int expected = (urg->received_last_index - urg->received_first_index) / cluster + 1;
    for (;;) {
        char *p = buffer;
        int n = connection_readline(&urg->connection, buffer + pending,
            BUFFER_SIZE - pending, urg->timeout);
        if (n < 0) { return io_error(urg); }
        if (!n) {
            if (pending || beams != expected) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            return beams;
        }
        if (n > 65 || n < 2) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
        if (buffer[pending + n - 1] != scip_checksum(buffer + pending, n - 1)) {
            return set_errno_and_return(urg, URG_CHECKSUM_ERROR);
        }
        pending += n - 1;
        while (pending) {
            int extra = *p == '&';
            int index;
            long distance;
            long strength = 0;
            if (pending < value_size + extra) { break; }
            if (extra) {
                if (!multi || beams == 0 || echo + 1 >= URG_MAX_ECHO) {
                    return set_errno_and_return(urg, URG_INVALID_RESPONSE);
                }
                ++echo;
                ++p;
                --pending;
            } else {
                if (beams >= expected) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
                echo = 0;
                ++beams;
            }
            index = (beams - 1) * stride + echo;
            distance = urg_scip_decode(p, each);
            if (has_intensity) { strength = urg_scip_decode(p + each, each); }
            if (distance < 0 || strength < 0 || strength > USHRT_MAX) {
                return set_errno_and_return(urg, URG_INVALID_RESPONSE);
            }
            if (multi && !extra) {
                int j;
                for (j = 0; j < stride; ++j) {
                    if (length) { length[index + j] = 0; }
                    if (intensity) { intensity[index + j] = 0; }
                }
            }
            if (length) { length[index] = distance; }
            if (intensity) { intensity[index] = (unsigned short)strength; }
            p += value_size;
            pending -= value_size;
        }
        memmove(buffer, p, pending);
    }
}

//! 距離データの取得
static int receive_data(urg_t *urg, long data[], unsigned short intensity[],
    long *time_stamp, unsigned long long *system_time_stamp, urg_measurement_type_t expected)
{
    char buffer[BUFFER_SIZE];
    urg_measurement_type_t type;
    int acknowledgments = 0;
    int n;
    long timestamp;
    /* A skipped/low-rate scan must have time to exist. Keep control commands
       on the caller's timeout; only acquisition includes two physical periods. */
    {
        int minimum = (int)(2 * urg->scan_usec * (urg->scanning_skip_scan + 1) / 1000);
        urg_io_begin(&urg->connection.io, minimum > urg->timeout ? minimum : urg->timeout);
    }
    for (;;) {
        n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
        if (n < 0) { return io_error(urg); }
        type = parse_distance_echoback(urg, buffer);
        if (type == URG_UNKNOWN) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
        if (type != URG_STOP) {
            int cluster = urg->received_skip_step ? urg->received_skip_step : 1;
            int configured_cluster = urg->scanning_skip_step ? urg->scanning_skip_step : 1;
            if ((expected != URG_UNKNOWN && expected != type) ||
                urg->received_range_data_byte != urg->range_data_byte ||
                urg->received_first_index != urg->scanning_first_step + urg->front_data_index ||
                urg->received_last_index != urg->scanning_last_step + urg->front_data_index ||
                cluster != configured_cluster) {
                return set_errno_and_return(urg, URG_MEASUREMENT_TYPE_MISMATCH);
            }
        }
        n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
        if (n < 0) { return io_error(urg); }
        if (n != 3) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
        memcpy(urg->last_status, buffer, 2);
        urg->last_status[2] = '\0';
        if (buffer[2] != scip_checksum(buffer, 2)) {
            return set_errno_and_return(urg, URG_CHECKSUM_ERROR);
        }
        if (type == URG_STOP) {
            if (strncmp(buffer, "00", 2)) { return set_errno_and_return(urg, URG_SENSOR_ERROR); }
            n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
            if (n != 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            urg->is_sending = urg->is_laser_on = URG_FALSE;
            return 0;
        }
        if (urg->specified_scan_times != 1 && !strncmp(buffer, "00", 2)) {
            if (++acknowledgments > 1) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
            if (n != 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            continue;
        }
        if (strncmp(buffer, urg->specified_scan_times == 1 ? "00" : "99", 2)) {
            /* Never interpret a sensor error as a measurement. */
            if (urg->error_handler) { urg->error_handler(buffer, urg); }
            return set_errno_and_return(urg, URG_SENSOR_ERROR);
        }
        break;
    }
    n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
    if (n < 0) { return io_error(urg); }
    if (n != 5) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
    if (buffer[4] != scip_checksum(buffer, 4)) { return set_errno_and_return(urg, URG_CHECKSUM_ERROR); }
    timestamp = urg_scip_decode(buffer, 4);
    if (timestamp < 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
    if (time_stamp) { *time_stamp = timestamp; }
    urg->timestamp_steady_ns = urg_monotonic_ns();
    if (system_time_stamp) { urg_get_walltime(system_time_stamp); }
    n = receive_length_data(urg, data, intensity, type, buffer);
    if (n > 0) { urg->last_errno = URG_NO_ERROR; }
    return n;
}

int urg_open_with_options(urg_t *urg, urg_connection_type_t connection_type,
             const char *device_or_address, long baudrate_or_port, const urg_io_options_t *options)
{
    int ret;
    long baudrate = baudrate_or_port;

    memset(urg, 0, sizeof(*urg));
    urg->connection.serial.fd = -1;
    urg->connection.tcpclient.sock_desc = -1;
    urg->is_active = URG_FALSE;
    urg->is_sending = URG_TRUE;
    urg->last_errno = URG_NOT_CONNECTED;
    urg->timeout = options ? options->read_timeout_ms : 1000;
    urg->scanning_skip_scan = 0;
    urg->error_handler = NULL;

    // デバイスへの接続
    ret = connection_open_options(&urg->connection, connection_type,
                          device_or_address, baudrate_or_port, options);

    if (ret < 0) {
        switch (connection_type) {
        case URG_SERIAL:
            urg->last_errno = URG_SERIAL_OPEN_ERROR;
            break;

        case URG_ETHERNET:
            urg->last_errno = URG_ETHERNET_OPEN_ERROR;
            break;

        default:
            urg->last_errno = URG_INVALID_RESPONSE;
            break;
        }
        return urg->last_errno;
    }

    // 指定したボーレートで URG と通信できるように調整
    if (connection_type == URG_ETHERNET) {
        // Ethernet のときは仮の通信速度を指定しておく
        baudrate = 115200;
    }

    ret = connect_urg_device(urg, baudrate);
    if (ret != URG_NO_ERROR) {
        urg_abort(urg);
        return set_errno_and_return(urg, ret);
    }
    urg->is_sending = URG_FALSE;

    // 変数の初期化
    urg->last_errno = URG_NO_ERROR;
    urg->range_data_byte = URG_COMMUNICATION_3_BYTE;
    urg->specified_scan_times = 0;
    urg->scanning_remain_times = 0;
    urg->is_laser_on = URG_FALSE;

    // パラメータ情報を取得
    ret = receive_parameter(urg);
    if (ret == URG_NO_ERROR) {
        urg->is_active = URG_TRUE;
    } else {
        urg_abort(urg);
    }
    return ret;
}


int urg_open(urg_t *urg, urg_connection_type_t type, const char *device, long value)
{
    return urg_open_with_options(urg, type, device, value, NULL);
}

void urg_abort(urg_t *urg)
{
    connection_close(&urg->connection);
    urg->is_active = urg->is_sending = urg->is_laser_on = URG_FALSE;
}

void urg_close(urg_t *urg)
{
    if (urg->is_active && (urg->is_sending || urg->is_laser_on)) {
        urg_recover_measurement(urg);
    }
    urg_abort(urg);
}

void urg_set_timeout_msec(urg_t *urg, int msec)
{
    urg->timeout = msec;
}


int urg_start_time_stamp_mode(urg_t *urg)
{
    const int expected[] = { 0, EXPECTED_END };
    int n;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    // TM0 を発行する
    n = scip_response(urg, "TM0\n", expected, urg->timeout, NULL, 0);
    if (n <= 0) {
        return set_errno_and_return(urg, URG_INVALID_RESPONSE);
    } else {
        return 0;
    }
}


long urg_time_stamp(urg_t *urg)
{
    const int expected[] = { 0, EXPECTED_END };
    char buffer[BUFFER_SIZE];
    char *p;
    int ret;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    ret = scip_response(urg, "TM1\n", expected,
                        urg->timeout, buffer, BUFFER_SIZE);
    if (ret < 0) {
        return ret;
    }

    // buffer からタイムスタンプを取得し、デコードして返す
    if (strcmp(buffer, "00P")) {
        // 最初の応答が "00P" でなければ戻る
        return set_errno_and_return(urg, URG_RECEIVE_ERROR);
    }
    p = buffer + 4;
    if (strlen(p) != 5) {
        return set_errno_and_return(urg, URG_RECEIVE_ERROR);
    }
    if (p[4] != scip_checksum(p, 4)) {
        return set_errno_and_return(urg, URG_CHECKSUM_ERROR);
    }
    return urg_scip_decode(p, 4);
}


int urg_stop_time_stamp_mode(urg_t *urg)
{
    int expected[] = { 0, EXPECTED_END };
    int n;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    // TM2 を発行する
    n = scip_response(urg, "TM2\n", expected, urg->timeout, NULL, 0);
    if (n <= 0) {
        return set_errno_and_return(urg, URG_INVALID_RESPONSE);
    } else {
        return 0;
    }
}


static int send_distance_command(urg_t *urg, int scan_times, int skip_scan,
                                 char single_scan_ch, char continuous_scan_ch,
                                 char scan_type_ch)
{
    char buffer[BUFFER_SIZE];
    int write_size = 0;
    int front_index = urg->front_data_index;
    int n;

    urg_io_begin(&urg->connection.io, urg->timeout);
    urg->specified_scan_times = (scan_times < 0) ? 0 : scan_times;
    urg->scanning_remain_times = urg->specified_scan_times;
    urg->scanning_skip_scan = (skip_scan < 0) ? 0 : skip_scan;
    if (scan_times >= 100) {
        // 計測回数が 99 を越える場合は、無限回のスキャンを行う
        urg->specified_scan_times = 0;
    }

    if (urg->scanning_remain_times == 1) {
        // レーザ発光を指示
        if (urg_laser_on(urg) < 0) { return urg->last_errno; }

        write_size = snprintf(buffer, BUFFER_SIZE, "%c%c%04d%04d%02d\n",
                              single_scan_ch, scan_type_ch,
                              urg->scanning_first_step + front_index,
                              urg->scanning_last_step + front_index,
                              urg->scanning_skip_step);
    } else {
        write_size = snprintf(buffer, BUFFER_SIZE, "%c%c%04d%04d%02d%01d%02d\n",
                              continuous_scan_ch, scan_type_ch,
                              urg->scanning_first_step + front_index,
                              urg->scanning_last_step + front_index,
                              urg->scanning_skip_step,
                              skip_scan, urg->specified_scan_times);
        urg->is_sending = URG_TRUE;
    }

    n = connection_write(&urg->connection, buffer, write_size);
    if (n != write_size) {
        return set_errno_and_return(urg, URG_SEND_ERROR);
    }

    return 0;
}


int urg_start_measurement(urg_t *urg, urg_measurement_type_t type,
                          int scan_times, int skip_scan)
{
    char range_byte_ch;
    int ret = 0;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    if ((skip_scan < 0) || (skip_scan > 9)) {

        return set_errno_and_return(urg, URG_INVALID_PARAMETER);
    }

    // !!! Mx 系, Nx 系の計測中のときは、QT を発行してから
    // !!! 計測開始コマンドを送信するようにする
    // !!! ただし、MD 計測中に MD を発行するように、同じコマンドの場合は
    // !!! Mx 系, Nx 系の計測は上書きすることができるようにする

    // 指定されたタイプのパケットを生成し、送信する
    switch (type) {
    case URG_DISTANCE:
        range_byte_ch =
            (urg->range_data_byte == URG_COMMUNICATION_2_BYTE) ? 'S' : 'D';
        ret = send_distance_command(urg, scan_times, skip_scan,
                                    'G', 'M', range_byte_ch);
        break;

    case URG_DISTANCE_INTENSITY:
        ret = send_distance_command(urg, scan_times, skip_scan,
                                    'G', 'M', 'E');
        break;

    case URG_MULTIECHO:
        ret = send_distance_command(urg, scan_times, skip_scan,
                                    'H', 'N', 'D');
        break;

    case URG_MULTIECHO_INTENSITY:
        ret = send_distance_command(urg, scan_times, skip_scan,
                                    'H', 'N', 'E');
        break;

    case URG_STOP:
    case URG_UNKNOWN:
    default:

        urg->last_errno = URG_INVALID_PARAMETER;
        ret = urg->last_errno;
        break;
    }

    return ret;
}


int urg_get_distance(urg_t *urg, long data[], long *time_stamp, unsigned long long *system_time_stamp)
{
    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }
    return receive_data(urg, data, NULL, time_stamp, system_time_stamp, URG_DISTANCE);
}


int urg_get_distance_intensity(urg_t *urg,
                               long data[], unsigned short intensity[],
                               long *time_stamp, unsigned long long *system_time_stamp)
{
    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    return receive_data(urg, data, intensity, time_stamp, system_time_stamp, URG_DISTANCE_INTENSITY);
}


int urg_get_multiecho(urg_t *urg, long data_multi[], long *time_stamp, unsigned long long *system_time_stamp)
{
    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    return receive_data(urg, data_multi, NULL, time_stamp, system_time_stamp, URG_MULTIECHO);
}


int urg_get_multiecho_intensity(urg_t *urg,
                                long data_multi[],
                                unsigned short intensity_multi[],
                                long *time_stamp, unsigned long long *system_time_stamp)
{
    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    return receive_data(urg, data_multi, intensity_multi, time_stamp, system_time_stamp, URG_MULTIECHO_INTENSITY);
}


int urg_recover_measurement(urg_t *urg)
{
    char buffer[BUFFER_SIZE];
    int lines;
    int n;
    urg_io_begin(&urg->connection.io, urg->timeout);
    if (connection_write(&urg->connection, "QT\n", 3) != 3) {
        return set_errno_and_return(urg, URG_SEND_ERROR);
    }
    /* A failed frame can leave payload and queued frames. Search for the exact
       QT echo, then require its complete checksummed acknowledgment. The byte,
       line and time limits are independent of sensor cooperation. */
    for (lines = 0; lines < 4096; ++lines) {
        n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
        if (n < 0) { return io_error(urg); }
        if (!strcmp(buffer, "QT")) {
            n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
            if (n != 3 || strcmp(buffer, "00P")) {
                return set_errno_and_return(urg, URG_INVALID_RESPONSE);
            }
            n = connection_readline(&urg->connection, buffer, sizeof(buffer), urg->timeout);
            if (n != 0) { return set_errno_and_return(urg, URG_INVALID_RESPONSE); }
            urg->is_sending = urg->is_laser_on = URG_FALSE;
            return set_errno_and_return(urg, URG_NO_ERROR);
        }
    }
    return set_errno_and_return(urg, URG_INVALID_RESPONSE);
}

int urg_stop_measurement(urg_t *urg)
{
    if (!urg->is_active) { return set_errno_and_return(urg, URG_NOT_CONNECTED); }
    return urg_recover_measurement(urg);
}

int urg_set_scanning_parameter(urg_t *urg, int first_step, int last_step,
                               int skip_step)
{
    // 設定の範囲外を指定したときは、エラーを返す
    if (((skip_step < 0) || (skip_step >= 100)) ||
        (first_step > last_step) ||
        (first_step < urg->first_data_index - urg->front_data_index) ||
        (last_step > (urg->last_data_index - urg->front_data_index))) {
        return set_errno_and_return(urg, URG_SCANNING_PARAMETER_ERROR);
    }

    urg->scanning_first_step = first_step;
    urg->scanning_last_step = last_step;
    urg->scanning_skip_step = skip_step;

    return set_errno_and_return(urg, URG_NO_ERROR);
}


int urg_set_connection_data_size(urg_t *urg,
                                 urg_range_data_byte_t data_byte)
{
    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    if ((data_byte != URG_COMMUNICATION_3_BYTE) &&
        (data_byte != URG_COMMUNICATION_2_BYTE)) {
        return set_errno_and_return(urg, URG_DATA_SIZE_PARAMETER_ERROR);
    }

    urg->range_data_byte = data_byte;

    return set_errno_and_return(urg, URG_NO_ERROR);
}


int urg_laser_on(urg_t *urg)
{
    int expected[] = { 0, 2, EXPECTED_END };
    int ret;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    if (urg->is_laser_on != URG_FALSE) {
        // 既にレーザが発光しているときは、コマンドを送信しないようにする
        urg->last_errno = 0;
        return urg->last_errno;
    }

    ret = scip_response(urg, "BM\n", expected, urg->timeout, NULL, 0);
    if (ret >= 0) {
        urg->is_laser_on = URG_TRUE;
        ret = 0;
    }
    return ret;
}


int urg_laser_off(urg_t *urg)
{
    return urg_stop_measurement(urg);
}


int urg_reboot(urg_t *urg)
{
    int expected[] = { 0, 1, EXPECTED_END };
    int ret;
    int i;

    if (!urg->is_active) {
        return set_errno_and_return(urg, URG_NOT_CONNECTED);
    }

    // ２回目の RB 送信後、接続を切断する
    for (i = 0; i < 2; ++i) {
        ret = scip_response(urg, "RB\n", expected, urg->timeout, NULL, 0);
        if (ret < 0) {
            return set_errno_and_return(urg, URG_INVALID_RESPONSE);
        }
    }
    urg->is_active = URG_FALSE;
    urg_close(urg);

    urg->last_errno = 0;
    return urg->last_errno;
}


void urg_sleep(urg_t *urg)
{
    enum { RECEIVE_BUFFER_SIZE = 4 };
    int sl_expected[] = { 0, EXPECTED_END };
    char receive_buffer[RECEIVE_BUFFER_SIZE];

    if (urg_stop_measurement(urg) != URG_NO_ERROR) {
        return;
    }

    scip_response(urg, "%SL\n", sl_expected, MAX_TIMEOUT,
                  receive_buffer, RECEIVE_BUFFER_SIZE);
}


void urg_wakeup(urg_t *urg)
{
    urg_stop_measurement(urg);
}


int urg_is_stable(urg_t *urg)
{
    const char *stat = urg_sensor_status(urg);
    return strncmp("Stable", stat, 6) ? 0 : 1;
}


static char *copy_token(char *dest, char *receive_buffer,
                        const char *start_str, const char *end_ch, int lines)
{
    size_t start_str_len = strlen(start_str);
    size_t end_ch_len = strlen(end_ch);
    int i;
    size_t j;

    for (j = 0; j < end_ch_len; ++j) {
        const char *p = receive_buffer;

        for (i = 0; i < lines && *p; ++i) {
            if (!strncmp(p, start_str, start_str_len)) {

                char *last_p = strchr(p + start_str_len, end_ch[j]);
                if (last_p) {
                    *last_p = '\0';
                    size_t len = (size_t)(last_p - (p + start_str_len));
                    if (len >= 80) { return NULL; }
                    memmove(dest, p + start_str_len, len);
                    dest[len] = '\0';
                    return dest;
                }
            }
            p += strlen(p) + 1;
        }
    }
    return NULL;
}


static const char *receive_command_response(urg_t *urg,
                                            char *buffer, int buffer_size,
                                            const char* command,
                                            int response_lines)
{
    const int vv_expected[] = { 0, EXPECTED_END };
    int ret;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = scip_response(urg, command, vv_expected, urg->timeout,
                        buffer, buffer_size);
    if (ret < response_lines) {
        return RECEIVE_ERROR_MESSAGE;
    }

    return NULL;
}


const char *urg_sensor_product_type(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "VV\n", VV_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "PROD:", ";", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}


const char *urg_sensor_serial_id(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "VV\n", VV_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "SERI:", ";", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}

const char *urg_sensor_vendor(urg_t *urg){
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "VV\n", VV_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "VEND:", ";", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}

const char *urg_sensor_firmware_version(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "VV\n", VV_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "FIRM:", "(;", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}

const char *urg_sensor_firmware_date(urg_t *urg)
{
    char buffer[BUFFER_SIZE * 64];
    const char *ret = receive_command_response(urg, buffer, sizeof(buffer), "VV\n", VV_RESPONSE_LINES);
    char *p;
    char *start;
    char *end;
    if (ret) { return ret; }
    p = copy_token(urg->return_buffer, buffer, "FIRM:", ";", 64);
    if (!p) { return RECEIVE_ERROR_MESSAGE; }
    start = strchr(p, '(');
    end = start ? strchr(start + 1, ')') : NULL;
    if (!end) { urg->return_buffer[0] = '\0'; return urg->return_buffer; }
    *end = '\0';
    memmove(urg->return_buffer, start + 1, (size_t)(end - start));
    return urg->return_buffer;
}

const char *urg_sensor_protocol_version(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "VV\n", VV_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "PROT:", ";", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}


const char *urg_sensor_status(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "II\n", II_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "STAT:", ";", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}


const char *urg_sensor_state(urg_t *urg)
{
    enum {
        RECEIVE_BUFFER_SIZE = BUFFER_SIZE * 64,
    };
    char receive_buffer[RECEIVE_BUFFER_SIZE];
    const char *ret;
    char *p;

    if (!urg->is_active) {
        return NOT_CONNECTED_MESSAGE;
    }

    ret = receive_command_response(urg, receive_buffer, RECEIVE_BUFFER_SIZE,
                                   "II\n", II_RESPONSE_LINES);
    if (ret) {
        return ret;
    }

    p = copy_token(urg->return_buffer,
                   receive_buffer, "MESM:", " (;", 64);
    return (p) ? p : RECEIVE_ERROR_MESSAGE;
}


void urg_set_error_handler(urg_t *urg, urg_error_handler handler)
{
    urg->error_handler = handler;
}
