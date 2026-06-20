#include "pzem.h"
#include <string.h>

/* ---- Modbus register map (from PZEM004T v3.0 datasheet) ---- */
#define CMD_RIR         0x04   /* Read Input Register */
#define CMD_WSR         0x06   /* Write Single Register */
#define CMD_REST        0x42   /* Reset energy */

#define WREG_ADDR       0x0002

#define RESPONSE_SIZE   25
#define UPDATE_TIME_MS  200
#define READ_TIMEOUT_MS 100

/* ---- module-private state (the C equivalent of the class's private members) ---- */
static UART_HandleTypeDef *pzem_uart;
static uint8_t pzem_addr;
static pzem_data_t pzem_values;
static uint32_t pzem_last_read;
static bool pzem_connected;

/* ---- interrupt-driven RX state ----
 * The ISR (HAL_UART_RxCpltCallback) fills this ring buffer one byte at a time
 * and re-arms itself. pzem_receive() below just waits for enough bytes to show
 * up here instead of blocking on HAL_UART_Receive. */
#define PZEM_RX_BUF_SIZE 64   /* bigger than the largest frame (25 bytes) with headroom */

static volatile uint8_t  pzem_rx_buf[PZEM_RX_BUF_SIZE];
static volatile uint16_t pzem_rx_head;   /* next write index, advanced by the ISR */
static volatile uint8_t  pzem_rx_byte;   /* single-byte landing pad HAL_UART_Receive_IT writes into */

/* ---- forward declarations of internal helpers ---- */
static uint16_t pzem_crc16(const uint8_t *data, uint16_t len);
static void pzem_set_crc(uint8_t *buf, uint16_t len);
static bool pzem_check_crc(const uint8_t *buf, uint16_t len);
static bool pzem_send_cmd8(uint8_t cmd, uint16_t rAddr, uint16_t val, bool check);
static uint16_t pzem_receive(uint8_t *resp, uint16_t len);
static void pzem_rx_reset_and_arm(void);

/* Pre-computed CRC16-Modbus table - plain flash array, no PROGMEM needed on STM32 */
static const uint16_t crcTable[] = {
    0X0000, 0XC0C1, 0XC181, 0X0140, 0XC301, 0X03C0, 0X0280, 0XC241,
    0XC601, 0X06C0, 0X0780, 0XC741, 0X0500, 0XC5C1, 0XC481, 0X0440,
    0XCC01, 0X0CC0, 0X0D80, 0XCD41, 0X0F00, 0XCFC1, 0XCE81, 0X0E40,
    0X0A00, 0XCAC1, 0XCB81, 0X0B40, 0XC901, 0X09C0, 0X0880, 0XC841,
    0XD801, 0X18C0, 0X1980, 0XD941, 0X1B00, 0XDBC1, 0XDA81, 0X1A40,
    0X1E00, 0XDEC1, 0XDF81, 0X1F40, 0XDD01, 0X1DC0, 0X1C80, 0XDC41,
    0X1400, 0XD4C1, 0XD581, 0X1540, 0XD701, 0X17C0, 0X1680, 0XD641,
    0XD201, 0X12C0, 0X1380, 0XD341, 0X1100, 0XD1C1, 0XD081, 0X1040,
    0XF001, 0X30C0, 0X3180, 0XF141, 0X3300, 0XF3C1, 0XF281, 0X3240,
    0X3600, 0XF6C1, 0XF781, 0X3740, 0XF501, 0X35C0, 0X3480, 0XF441,
    0X3C00, 0XFCC1, 0XFD81, 0X3D40, 0XFF01, 0X3FC0, 0X3E80, 0XFE41,
    0XFA01, 0X3AC0, 0X3B80, 0XFB41, 0X3900, 0XF9C1, 0XF881, 0X3840,
    0X2800, 0XE8C1, 0XE981, 0X2940, 0XEB01, 0X2BC0, 0X2A80, 0XEA41,
    0XEE01, 0X2EC0, 0X2F80, 0XEF41, 0X2D00, 0XEDC1, 0XEC81, 0X2C40,
    0XE401, 0X24C0, 0X2580, 0XE541, 0X2700, 0XE7C1, 0XE681, 0X2640,
    0X2200, 0XE2C1, 0XE381, 0X2340, 0XE101, 0X21C0, 0X2080, 0XE041,
    0XA001, 0X60C0, 0X6180, 0XA141, 0X6300, 0XA3C1, 0XA281, 0X6240,
    0X6600, 0XA6C1, 0XA781, 0X6740, 0XA501, 0X65C0, 0X6480, 0XA441,
    0X6C00, 0XACC1, 0XAD81, 0X6D40, 0XAF01, 0X6FC0, 0X6E80, 0XAE41,
    0XAA01, 0X6AC0, 0X6B80, 0XAB41, 0X6900, 0XA9C1, 0XA881, 0X6840,
    0X7800, 0XB8C1, 0XB981, 0X7940, 0XBB01, 0X7BC0, 0X7A80, 0XBA41,
    0XBE01, 0X7EC0, 0X7F80, 0XBF41, 0X7D00, 0XBDC1, 0XBC81, 0X7C40,
    0XB401, 0X74C0, 0X7580, 0XB541, 0X7700, 0XB7C1, 0XB681, 0X7640,
    0X7200, 0XB2C1, 0XB381, 0X7340, 0XB101, 0X71C0, 0X7080, 0XB041,
    0X5000, 0X90C1, 0X9181, 0X5140, 0X9301, 0X53C0, 0X5280, 0X9241,
    0X9601, 0X56C0, 0X5780, 0X9741, 0X5500, 0X95C1, 0X9481, 0X5440,
    0X9C01, 0X5CC0, 0X5D80, 0X9D41, 0X5F00, 0X9FC1, 0X9E81, 0X5E40,
    0X5A00, 0X9AC1, 0X9B81, 0X5B40, 0X9901, 0X59C0, 0X5880, 0X9841,
    0X8801, 0X48C0, 0X4980, 0X8941, 0X4B00, 0X8BC1, 0X8A81, 0X4A40,
    0X4E00, 0X8EC1, 0X8F81, 0X4F40, 0X8D01, 0X4DC0, 0X4C80, 0X8C41,
    0X4400, 0X84C1, 0X8581, 0X4540, 0X8701, 0X47C0, 0X4680, 0X8641,
    0X8201, 0X42C0, 0X4380, 0X8341, 0X4100, 0X81C1, 0X8081, 0X4040
};

void pzem_init(UART_HandleTypeDef *huart, uint8_t addr)
{
    if (addr < 0x01 || addr > 0xF8)
    {
        addr = PZEM_DEFAULT_ADDR;
    }

    pzem_uart = huart;
    pzem_addr = addr;
    pzem_last_read = 0;
    pzem_connected = false;

    memset(&pzem_values, 0, sizeof(pzem_values));

    /* Start listening immediately - arms the first 1-byte interrupt receive.
     * From now on, bytes arrive via HAL_UART_RxCpltCallback() in the background. */
    pzem_rx_reset_and_arm();
}

bool pzem_update(void)
{
    uint8_t response[RESPONSE_SIZE];

    /* Rate-limit: only actually poll the sensor every UPDATE_TIME_MS.
     * This mirrors the original _lastRead check but uses HAL_GetTick()
     * instead of millis() - non-blocking, doesn't stall the main loop. */
    if ((HAL_GetTick() - pzem_last_read) > UPDATE_TIME_MS)
    {
        pzem_last_read = HAL_GetTick();
    }
    else
    {
        return true; /* too soon, cached values are still considered fresh */
    }

    /* Request 10 registers starting at 0x0000 */
    if (!pzem_send_cmd8(CMD_RIR, 0x00, 0x0A, false))
    {
        return false;
    }

    if (pzem_receive(response, RESPONSE_SIZE) != RESPONSE_SIZE)
    {
        return false;
    }

    pzem_values.voltage = ((uint32_t)response[3] << 8 |
                            (uint32_t)response[4]) / 10.0f;

    pzem_values.current = ((uint32_t)response[5] << 8 |
                            (uint32_t)response[6] |
                            (uint32_t)response[7] << 24 |
                            (uint32_t)response[8] << 16) / 1000.0f;

    pzem_values.power = ((uint32_t)response[9] << 8 |
                          (uint32_t)response[10] |
                          (uint32_t)response[11] << 24 |
                          (uint32_t)response[12] << 16) / 10.0f;

    pzem_values.energy = ((uint32_t)response[13] << 8 |
                           (uint32_t)response[14] |
                           (uint32_t)response[15] << 24 |
                           (uint32_t)response[16] << 16) / 1000.0f;

    pzem_values.frequency = ((uint32_t)response[17] << 8 |
                              (uint32_t)response[18]) / 10.0f;

    pzem_values.pf = ((uint32_t)response[19] << 8 |
                       (uint32_t)response[20]) / 100.0f;

    pzem_values.alarms = ((uint32_t)response[21] << 8 |
                           (uint32_t)response[22]);

    return true;
}

float pzem_get_voltage(void)   { return pzem_values.voltage; }
float pzem_get_current(void)   { return pzem_values.current; }
float pzem_get_power(void)     { return pzem_values.power; }
float pzem_get_energy(void)    { return pzem_values.energy; }
float pzem_get_frequency(void) { return pzem_values.frequency; }
float pzem_get_pf(void)        { return pzem_values.pf; }
bool  pzem_get_alarm(void)     { return pzem_values.alarms != 0x0000; }

bool pzem_reset_energy(void)
{
    uint8_t buffer[4] = { pzem_addr, CMD_REST, 0x00, 0x00 };
    uint8_t reply[5];

    pzem_set_crc(buffer, 4);
    pzem_rx_reset_and_arm();
    HAL_UART_Transmit(pzem_uart, buffer, 4, READ_TIMEOUT_MS);

    uint16_t length = pzem_receive(reply, 5);

    /* NOTE: kept identical to the original logic (length == 0 || length == 5 -> false).
     * This looks like a bug in the upstream library (a successful reply IS 5 bytes),
     * but it's preserved here for parity. Worth revisiting once verified on hardware. */
    if (length == 0 || length == 5)
    {
        return false;
    }

    return true;
}

bool pzem_set_address(uint8_t addr)
{
    if (addr < 0x01 || addr > 0xF7)
    {
        return false;
    }

    if (!pzem_send_cmd8(CMD_WSR, WREG_ADDR, addr, true))
    {
        return false;
    }

    pzem_addr = addr;
    return true;
}

/* ---- internal helpers ---- */

static bool pzem_send_cmd8(uint8_t cmd, uint16_t rAddr, uint16_t val, bool check)
{
    uint8_t sendBuffer[8];
    uint8_t respBuffer[8];

    sendBuffer[0] = pzem_addr;
    sendBuffer[1] = cmd;
    sendBuffer[2] = (rAddr >> 8) & 0xFF;
    sendBuffer[3] = rAddr & 0xFF;
    sendBuffer[4] = (val >> 8) & 0xFF;
    sendBuffer[5] = val & 0xFF;

    pzem_set_crc(sendBuffer, 8);

    pzem_rx_reset_and_arm();
    HAL_UART_Transmit(pzem_uart, sendBuffer, 8, READ_TIMEOUT_MS);

    if (check)
    {
        if (pzem_receive(respBuffer, 8) == 0)
        {
            return false;
        }
        if (memcmp(sendBuffer, respBuffer, 8) != 0)
        {
            return false;
        }
    }

    return true;
}

/* Re-arms the next single-byte interrupt receive and clears the ring buffer.
 * Call this right before sending a command, so any leftover/stale bytes from
 * a previous transaction don't corrupt the next frame. */
static void pzem_rx_reset_and_arm(void)
{
    pzem_rx_head = 0;
    HAL_UART_Receive_IT(pzem_uart, (uint8_t *)&pzem_rx_byte, 1);
}

/*!
 * HAL_UART_RxCpltCallback
 *
 * Global HAL callback - fires once per received byte, since we always re-arm
 * for exactly 1 byte at a time. This project only has USART1 active, so no
 * need to branch on huart->Instance; if you add another interrupt-driven UART
 * later, add that check here.
*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != pzem_uart->Instance)
    {
        return;
    }

    if (pzem_rx_head < PZEM_RX_BUF_SIZE)
    {
        pzem_rx_buf[pzem_rx_head++] = pzem_rx_byte;
    }
    /* else: buffer full, byte dropped - shouldn't happen given PZEM frames
     * are at most 25 bytes and the buffer is 64 */

    /* Re-arm immediately so the next byte isn't missed */
    HAL_UART_Receive_IT(pzem_uart, (uint8_t *)&pzem_rx_byte, 1);
}

/* Waits for `len` bytes to accumulate in the ring buffer (filled by the ISR
 * above), then copies them out and checks CRC - same external behaviour as
 * the old blocking version, just sourced from the background-filled buffer
 * instead of calling HAL_UART_Receive directly. */
static uint16_t pzem_receive(uint8_t *resp, uint16_t len)
{
    uint32_t startTime = HAL_GetTick();

    while ((pzem_rx_head < len) && ((HAL_GetTick() - startTime) < READ_TIMEOUT_MS))
    {
        /* busy-wait - the ISR is filling pzem_rx_head in the background */
    }

    uint16_t available = pzem_rx_head;
    if (available > len)
    {
        available = len; /* ignore any extra trailing bytes */
    }

    memcpy(resp, (const uint8_t *)pzem_rx_buf, available);

    if (!pzem_check_crc(resp, available))
    {
        pzem_connected = false;
        return 0;
    }

    pzem_connected = true;
    return available;
}

static bool pzem_check_crc(const uint8_t *buf, uint16_t len)
{
    if (len <= 2)
    {
        return false;
    }

    uint16_t crc = pzem_crc16(buf, len - 2);
    return ((uint16_t)buf[len - 2] | (uint16_t)buf[len - 1] << 8) == crc;
}

static void pzem_set_crc(uint8_t *buf, uint16_t len)
{
    if (len <= 2)
    {
        return;
    }

    uint16_t crc = pzem_crc16(buf, len - 2);
    buf[len - 2] = crc & 0xFF;
    buf[len - 1] = (crc >> 8) & 0xFF;
}

static uint16_t pzem_crc16(const uint8_t *data, uint16_t len)
{
    uint8_t nTemp;
    uint16_t crc = 0xFFFF;

    while (len--)
    {
        nTemp = *data++ ^ crc;
        crc >>= 8;
        crc ^= crcTable[nTemp];
    }

    return crc;
}
