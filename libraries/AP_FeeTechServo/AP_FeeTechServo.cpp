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
  use a broadcast ping to find attached servos
 */
void AP_FeeTechServo::detect_servos(void)
{
   // uint8_t txpacket[10] {};

   // txpacket[PKT_ID] = BROADCAST_ID;
   // txpacket[PKT_LENGTH_L] = 3;
   // txpacket[PKT_LENGTH_H] = 0;
   // txpacket[PKT_INSTRUCTION] = INST_PING;

    // give plenty of time for replies from all servos
    last_send_us = AP_HAL::micros();
    delay_time_us += 1000 * us_per_byte;
}

/*
  broadcast configure all servos
 */
void AP_FeeTechServo::configure_servos(void)
{
    // disable torque control
   // send_command(BROADCAST_ID, REG_TORQUE_ENABLE, 0, 1);

        // disable replies unless we read
   // send_command(BROADCAST_ID, REG_STATUS_RETURN, STATUS_RETURN_READ, 1);

    // use position control mode
   // send_command(BROADCAST_ID, REG_OPERATING_MODE, OPMODE_POS_CONTROL, 1);

    // enable torque control
   // send_command(BROADCAST_ID, REG_TORQUE_ENABLE, 1, 1);
}


/*
  send a command to a single servo, changing a register value
 */
void AP_FeeTechServo::send_command(uint8_t id, uint16_t reg, uint32_t value, uint8_t len)
{
   // uint8_t txpacket[16] {};

   // txpacket[PKT_ID] = id;
   // txpacket[PKT_LENGTH_L] = 5 + len;
   // txpacket[PKT_LENGTH_H] = 0;
   // txpacket[PKT_INSTRUCTION] = INST_WRITE;
   // txpacket[PKT_INSTRUCTION+1] = SCS_LOBYTE(reg);
   // txpacket[PKT_INSTRUCTION+2] = SCS_HIBYTE(reg);

    // Register values are transmitted as little-endian.
    value = htole32(value);
    //memcpy(&txpacket[PKT_INSTRUCTION+3], &value, MIN(len,4));

    //send_packet(txpacket);
}

/*
  read response bytes
 */
void AP_FeeTechServo::read_bytes(void)
{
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
        send_command(i+1, FT_REG_GOAL_POSITION, value, 4);
    }
}

#endif  // AP_FEETECHSERVO_ENABLED
