/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the license, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
   implementation of FeeTech Smart Servor Bus Protocol for controlling Servos
 */

#include "AP_FeeTechServo.h"

#if AP_FEETECHSERVO_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Math/AP_Math.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL& hal;

#define FT_BROADCAST_ID 0xFE
#define FT_MAX_ID       0xFD

//FeeTech protocol instructions
#define FT_INST_PING       0x01
#define FT_INST_READ       0x02
#define FT_INST_WRITE      0x03
#define FT_INST_REG_WRITE  0x04
#define FT_INST_ACTION     0x05
#define FT_INST_RESET      0x06
#define FT_INST_SYNC_WRITE 0x83

// 2.0 protocol packet offsets
#define PKT_HEADER0     0
#define PKT_HEADER1     1
#define PKT_ID          2
#define PKT_LENGTH_L    3
#define PKT_LENGTH_H    4
#define PKT_INSTRUCTION 5
#define PKT_ERROR       6
#define PKT_PARAMETER0  6

// FeeTech Register Addresses: SCS / SCSCL family
#define FT_REG_END_FLAG       2
#define FT_REG_ID             5
#define FT_REG_BAUD_RATE      6
#define FT_REG_RESPONSE_LEVEL 8
#define FT_REG_MIN_ANGLE      9
#define FT_REG_MAX_ANGLE     11
#define FT_REG_TORQUE_ENABLE 40
#define FT_REG_GOAL_POSITION 42
#define FT_REG_GOAL_TIME     44
#define FT_REG_GOAL_SPEED    46
#define FT_REG_LOCK          48
#define FT_REG_PRESENT_POS   56
#define FT_REG_PRESENT_SPEED 58
#define FT_REG_PRESENT_LOAD  60
#define FT_REG_PRESENT_VOLT  62
#define FT_REG_PRESENT_TEMP  63
#define FT_REG_STATUS        65
#define FT_REG_MOVING        66

#define FT_POS_MAX_SCS 1023
#define FT_POS_MAX_STS 4095

// how many times to send servo configure msgs
#define CONFIGURE_SERVO_COUNT 4

// how many times to send servo detection
#define DETECT_SERVO_COUNT 4

const AP_Param::GroupInfo AP_FeeTechServo::var_info[] = {

    // @Param: POSMIN
    // @DisplayName: FeeTech servo position min
    // @Description: Position minimum at servo min value. This should be within the position control range of the servos, normally 0 to 1023
    // @Range: 0 1023
    // @User: Standard
    AP_GROUPINFO("POSMIN", 1, AP_FeeTechServo, pos_min, 0),

    // @Param: POSMAX
    // @DisplayName: Feetech servo position max
    // @Description: Position maximum at servo max value. This should be within the positoin control range of the servos, normally 0 to 1023
    // @Range: 0 1023
    // @User: Standard
    AP_GROUPINFO("POSMAX", 2, AP_FeeTechServo, pos_max, FT_POS_MAX_SCS),

    AP_GROUPEND
};

// constructor
AP_FeeTechServo::AP_FeeTechServo(void)
{
    // set defaults from the parameter table
    AP_Param::setup_object_defaults(this, var_info);
}

void AP_FeeTechServo::init(void)
{
    AP_SerialManager &serial_manager = AP::serialmanager();
    port = serial_manager.find_serial(AP_SerialManager::SerialProtocol_FeeTechServo, 0);
    if (port) {
        baudrate = serial_manager.find_baudrate(AP_SerialManager::SerialProtocol_FeeTechServo, 0);
        us_per_byte = 10 * 1e6 / baudrate;
        us_gap = 4 * 1e6 / baudrate;
    }
}

/*
  send a feetech servo packet
 */
void AP_FeeTechServo::send_packet(uint8_t *txpacket){
    // calc packet length
    uint16_t total_packet_length = 0;

    // make packet header
    txpacket[PKT_HEADER0]   = 0xFF;
    txpacket[PKT_HEADER1]   = 0xFF;

    port->write(txpacket, total_packet_length);

    delay_time_us += total_packet_length * us_per_byte + us_gap;
}

/*
  loop through possible servos to find attached servos
 */
void AP_FeeTechServo::detect_servos(void)
{
}

/*
  broadcast configure all servos
 */
void AP_FeeTechServo::configure_servos(void)
{
}


/*
  send a command to a single servo, changing a register value
 */
void AP_FeeTechServo::send_command(uint8_t id, uint16_t reg, uint8_t instruct, uint32_t value, uint8_t len)
{
        uint8_t txpacket[16] {};
        txpacket[0] = 0xFF;
        txpacket[1] = 0xFF;
        txpacket[2] = id;
        switch (reg){
            case FT_INST_PING:
                break;
            case FT_INST_READ:
                break;
            case FT_INST_WRITE:
                break;
            case FT_INST_REG_WRITE:
                break;
            case FT_INST_ACTION:
                break;
            case FT_INST_RESET:
                break;
            case FT_INST_SYNC_WRITE:
                break;
        }
        

        send_packet(txpacket);
}

/*
  read response bytes
 */
void AP_FeeTechServo::read_bytes(void)
{
    uint32_t n = port->available();
    if (n == 0 && pktbuf_ofs < 7) {
        return;
    }

    if (n > sizeof(pktbuf) - pktbuf_ofs) {
        n = sizeof(pktbuf) - pktbuf_ofs;
    }
    for (uint8_t i=0; i<n; i++) {
        pktbuf[pktbuf_ofs++] = port->read();
    }

    // discard bad leading data. This should be rare
    while (pktbuf_ofs >= 4 &&
           (pktbuf[0] != 0xFF || pktbuf[1] != 0xFF || pktbuf[2] != 0xFD || pktbuf[3] != 0x00)) {
        memmove(pktbuf, &pktbuf[1], pktbuf_ofs-1);
        pktbuf_ofs--;
    }

    if (pktbuf_ofs < 10) {
        // not enough data yet
        return;
    }

    uint16_t total_packet_length = 6;
    if (total_packet_length > sizeof(pktbuf)) {
        pktbuf_ofs = 0;
        return;
    }
    if (pktbuf_ofs < total_packet_length) {
        // more data needed
        return;
    }

    // process full packet
    process_packet(pktbuf, total_packet_length);

    memmove(pktbuf, &pktbuf[total_packet_length], pktbuf_ofs - total_packet_length);
    pktbuf_ofs -= total_packet_length;
}

/*
  process a packet from a servo
 */
void AP_FeeTechServo::process_packet(const uint8_t *pkt, uint8_t length)
{
}

void AP_FeeTechServo::update()
{
    if (!initialised) {
        initialised = true;
        init();
        last_send_us = AP_HAL::micros();
        return;
    }
    
    if (port == nullptr) {
        return;
    }

    read_bytes();

    uint32_t now = AP_HAL::micros();
    if (last_send_us != 0 && now - last_send_us < delay_time_us) {
        // waiting for last send to complete
        return;
    }

    if (detection_count < DETECT_SERVO_COUNT) {
        detection_count++;
        detect_servos();
        return;
    }

    if (servo_mask == 0) {
        return;
    }

    if (configured_servos < CONFIGURE_SERVO_COUNT) {
        configured_servos++;
        last_send_us = now;
        configure_servos();
        return;
    }

    last_send_us = now;
    delay_time_us = 0;

    // loop for all 16 channels
    for (uint8_t i=0; i<NUM_SERVO_CHANNELS; i++) {
        if (((1U<<i) & servo_mask) == 0) {
            continue;
        }
        SRV_Channel *c = SRV_Channels::srv_channel(i);
        if (c == nullptr) {
            continue;
        }
        const uint16_t pwm = c->get_output_pwm();
        const uint16_t min = c->get_output_min();
        const uint16_t max = c->get_output_max();
        float v = float(pwm - min) / (max - min);
        uint32_t value = pos_min + v * (pos_max - pos_min);
        send_command(i+1, FT_REG_GOAL_POSITION, 0, value, 4);
    }
}

#endif  // AP_FEETECHSERVO_ENABLED
