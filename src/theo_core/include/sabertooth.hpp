#ifndef THEODWYNROS_THEOCORE_SABERTOOTH_
#define THEODWYNROS_THEOCORE_SABERTOOTH_

#include <boost/asio.hpp>
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "theo_msgs/msg/theo_mechanum_cmd.hpp"

/**
 * @brief Minimal wrapper around a Boost.Asio serial port for talking to a Sabertooth.
 *
 * Supports two mutually exclusive protocols, selected at build time by the
 * USE_SABERTOOTH_SIMPLESERIAL CMake option (default OFF):
 *  - OFF: packetized serial; use writeSerialPacket().
 *  - ON:  simplified serial (legacy); use writeSerialUI8().
 * Calling the method for the other protocol prints an error and returns -1.
 */
class SabertoothSerialWriter
{

public:
    /// IO service the serial port is attached to.
    boost::asio::io_service &io_srvc;
    /// Underlying serial port.
    boost::asio::serial_port serial;

    /// @param io_srvc_in IO service used to construct the serial port.
    SabertoothSerialWriter(boost::asio::io_service &);
    /// @brief Closes the serial port.
    ~SabertoothSerialWriter();

    /**
     * @brief Opens the port and sets the baud rate, closing it first if already open.
     * @param portname Device path (e.g. /dev/ttyTHS1).
     * @param baudrate Baud rate.
     * @param timeout Serial timeout in deci-seconds (default 5, i.e. 500 ms). If no valid packet
     *                arrives within this time the Sabertooth stops its motors. Only sent in
     *                packetized serial mode; ignored in simplified serial mode.
     * @return 0 on success, -1 on failure (error is printed to stderr).
     */
    int configureSerial(const std::string &, unsigned int, uint8_t = 5);

    /**
     * @brief Writes one raw byte to the port (simplified serial builds only).
     * @param uint8_in Byte to write.
     * @return 0 on success, -1 on failure, including when built for packetized serial.
     */
    int writeSerialUI8(uint8_t);

    /**
     * @brief Writes a 4-byte packetized serial frame (address 128, command, data, checksum).
     *
     * The checksum is (128 + command + data) & 0x7F. Data is clamped to [0, 127].
     * Only available in packetized serial builds.
     * @param command Sabertooth command byte (e.g. 0/1 motor 1 fwd/rev, 4/5 motor 2 fwd/rev).
     * @param data    Command data byte, clamped to 0-127.
     * @return 0 on success, -1 on failure, including when built for simplified serial.
     */
    int writeSerialPacket(uint8_t, uint8_t);

    /// @brief Returns whether the serial port is open.
    bool is_open();

    /// @brief Closes the serial port.
    void close();

private:
    /// @brief Throwing implementation of configureSerial(); also sends the timeout packet in packetized mode.
    void _configureSerial(const std::string &, unsigned int,  uint8_t = 5);
};

/**
 * @brief Driver for one Sabertooth motor controller.
 *
 * In packetized serial mode (default) each motor is commanded with a (command, data) packet:
 * motor 0 uses commands 0 (forward) / 1 (reverse), motor 1 uses 4 / 5, with data = |throttle| * 127.
 * With USE_SABERTOOTH_SIMPLESERIAL, motor 0 is commanded with bytes 1-127 (64 = stop)
 * and motor 1 with bytes 128-255 (192 = stop).
 * The Sabertooth DIP switches must match the selected mode (address 128).
 */
class SingleSabertooth
{

public:
    /// IO service shared with the serial writer.
    boost::asio::io_service &io_srvc;
    /// Serial connection to the controller.
    SabertoothSerialWriter serial_writer;

    /**
     * @param io_srvc_in IO service for the serial port.
     * @param portname   Serial device path.
     * @param baudrate   Baud rate.
     */
    SingleSabertooth(boost::asio::io_service &, const std::string &, unsigned int);

    /// @brief Stops both motors by sending zero throttle.
    ~SingleSabertooth();

    /**
     * @brief Sends throttle commands to both motors of this controller.
     *
     * Uses packetized or simplified serial depending on the build option.
     * @param throttle_0 Throttle for motor 0 in [-1, 1].
     * @param throttle_1 Throttle for motor 1 in [-1, 1].
     */
    void sendThrottles(double, double);

private:
    /// @brief Command/data pair for one motor. In simplified serial mode only data is used (the full byte).
    struct SabertoothPacket
    {
        /// Packetized serial command byte.
        uint8_t command;
        /// Packetized serial data byte (or the raw command byte in simplified serial).
        uint8_t data;
        /// @param command Command byte.
        /// @param data Data byte.
        explicit SabertoothPacket(uint8_t, uint8_t);
    };
    /// @brief Converts a [-1, 1] throttle to a motor 0 packet (packetized: command 0/1; simplified: byte 1-127, 64 = stop).
    SabertoothPacket _convertThrottle_0(double) const;
    /// @brief Converts a [-1, 1] throttle to a motor 1 packet (packetized: command 4/5; simplified: byte 128-255, 192 = stop).
    SabertoothPacket _convertThrottle_1(double) const;
};

/// @brief Pair of Sabertooth controllers driving four motors, each on its own serial port.
class DualSabertooth
{

public:
    /// IO service shared with both controllers.
    boost::asio::io_service &io_srvc;
    /// First controller (throttles 0 and 1).
    SingleSabertooth saber_0;
    /// Second controller (throttles 2 and 3).
    SingleSabertooth saber_1;

    /**
     * @param io_srvc_in IO service for the serial ports.
     * @param portname_0 Serial device path of the first controller.
     * @param portname_1 Serial device path of the second controller.
     * @param baudrate   Baud rate used for both ports.
     */
    DualSabertooth(boost::asio::io_service &, const std::string &, const std::string &, unsigned int);

    /**
     * @brief Sends throttles to all four motors; each in [-1, 1].
     * @param throttle_0 Motor 0 (saber_0).
     * @param throttle_1 Motor 1 (saber_0).
     * @param throttle_2 Motor 2 (saber_1).
     * @param throttle_3 Motor 3 (saber_1).
     */
    void sendThrottles(double, double, double, double);
};

/// @brief ROS node that forwards mecanum throttle commands to the Sabertooth controllers over serial.
class SabertoothSubscriber : public rclcpp::Node
{

public:
    /// IO service used by the serial connections.
    boost::asio::io_service &io_srvc;
    /// Serial device path of the first controller (ROS parameter portname_0).
    std::string portname_0;
    /// Serial device path of the second controller (ROS parameter portname_1).
    std::string portname_1;
    /// Serial baud rate (ROS parameter baudrate).
    int32_t baudrate;

    /// @param io_srvc_in IO service for the serial ports.
    SabertoothSubscriber(boost::asio::io_service &);

private:
    /// Controller pair; null until constructed.
    std::unique_ptr<DualSabertooth> sabertooth_ptr;
    /// Subscription to throttle commands.
    rclcpp::Subscription<theo_msgs::msg::TheoMechanumCmd>::SharedPtr subscription_;

    /**
     * @brief Forwards a throttle command to the controllers (throttles 2 and 3 are swapped to match wiring).
     * @param msg Throttle command.
     */
    void serialCallback(const theo_msgs::msg::TheoMechanumCmd::SharedPtr) const;
};

#endif
