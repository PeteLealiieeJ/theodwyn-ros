#include "sabertooth.hpp"

// ----------------------------------------------------------
// Simple Serial Connection
// ----------------------------------------------------------

SabertoothSerialWriter::SabertoothSerialWriter(boost::asio::io_service &io_srvc_in)
    : io_srvc(io_srvc_in), serial(io_srvc)
{
}

SabertoothSerialWriter::~SabertoothSerialWriter()
{
    close();
}

int SabertoothSerialWriter::configureSerial(
    const std::string &portname,
    unsigned int baudrate,
    [[maybe_unused]] uint8_t timeout)
{
    try
    {
        _configureSerial(portname, baudrate, timeout);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Could not configure properly "
                  << portname << ": " << e.what()
                  << std::endl;
        return -1;
    }
    return 0;
}

void SabertoothSerialWriter::_configureSerial(
    const std::string &portname,
    unsigned int baudrate,
    [[maybe_unused]] uint8_t timeout)
{
    if (serial.is_open())
        serial.close();
    serial.open(portname);
    serial.set_option(
        boost::asio::serial_port::baud_rate(baudrate));

#if !USE_SABERTOOTH_SIMPLESERIAL
    // this sets a serial timeout for the motors and is only available in packetized serial mode
    uint8_t to_checksum = (142 + timeout) & 0x7F; // from sabertooth docs, 0x7F hex-127
    std::vector<uint8_t> to_packet = {128, 14, timeout, to_checksum};
    boost::asio::write(serial, boost::asio::buffer(to_packet));
#endif
}

int SabertoothSerialWriter::writeSerialUI8([[maybe_unused]] uint8_t uint8_in)
{
#if USE_SABERTOOTH_SIMPLESERIAL
    try
    {
        boost::asio::write(serial, boost::asio::buffer(&uint8_in, 1));
    }
    catch (boost::system::error_code &e)
    {
        std::cerr << "Could not write properly : "
                  << e.message()
                  << std::endl;
        return -1;
    }
    return 0;

#else
    std::cerr << "This build was compiled to use sabertooth packetized serial and this method isn't expected to be called. "
              << "Please recompile and set USE_SABERTOOTH_SIMPLESERIAL build flag to ON."
              << std::endl;
    return -1;

#endif
}

int SabertoothSerialWriter::writeSerialPacket([[maybe_unused]] uint8_t command, [[maybe_unused]] uint8_t data)
{
#if USE_SABERTOOTH_SIMPLESERIAL
    std::cerr << "This build was compiled to use sabertooth simple serial and this method isn't expected to be called. "
              << "Please recompile and set USE_SABERTOOTH_SIMPLESERIAL build flag to OFF."
              << std::endl;
    return -1;

#else
    uint8_t clamped_data = std::clamp<uint8_t>(data, 0, 127);
    uint8_t checksum = (128 + command + clamped_data) & 0x7F; // from sabertooth docs, 0x7F hex-127
    std::vector<uint8_t> packet = {128, command, clamped_data, checksum};

    try
    {
        boost::asio::write(serial, boost::asio::buffer(packet));
    }
    catch (boost::system::error_code &e)
    {
        std::cerr << "Could not write properly : "
                  << e.message()
                  << std::endl;
        return -1;
    }
    return 0;

#endif
};

bool SabertoothSerialWriter::is_open()
{
    return serial.is_open();
}

void SabertoothSerialWriter::close()
{
    serial.close();
}

// ----------------------------------------------------------
// Sabertooth
// ----------------------------------------------------------

SingleSabertooth::SingleSabertooth(
    boost::asio::io_service &io_srvc_in,
    const std::string &portname,
    unsigned int baudrate) : io_srvc(io_srvc_in), serial_writer(io_srvc)
{
    serial_writer.configureSerial(portname, baudrate);
}

SingleSabertooth::~SingleSabertooth()
{
    sendThrottles(0., 0.);
}

SingleSabertooth::SabertoothPacket::SabertoothPacket(uint8_t command, uint8_t data) : command(command), data(data) {};

#if USE_SABERTOOTH_SIMPLESERIAL
void SingleSabertooth::sendThrottles(
    double throttle_0,
    double throttle_1)
{
    SabertoothPacket packet_0 = _convertThrottle_0(throttle_0);
    SabertoothPacket packet_1 = _convertThrottle_1(throttle_1);

    serial_writer.writeSerialUI8(packet_0.data);
    serial_writer.writeSerialUI8(packet_1.data);
}

SingleSabertooth::SabertoothPacket SingleSabertooth::_convertThrottle_0(double throttle_0) const
{
    int sigout = 64;
    if (throttle_0 > 0.)
    {
        sigout = std::min(
            (int)std::round(64. + throttle_0 * 63.),
            127);
    }
    else if (throttle_0 < 0.)
    {
        sigout = std::max(
            (int)std::round(64. + throttle_0 * 63.),
            1);
    }
    return SabertoothPacket(0, sigout);
}

SingleSabertooth::SabertoothPacket SingleSabertooth::_convertThrottle_1(double throttle_1) const
{
    int sigout = 192;
    if (throttle_1 > 0.)
    {
        sigout = std::min(
            (int)std::round(192. + throttle_1 * 63.),
            255);
    }
    else if (throttle_1 < 0.)
    {
        sigout = std::max(
            (int)std::round(192. + throttle_1 * 64.),
            128);
    }
    return SabertoothPacket(0, sigout);
}
#else
void SingleSabertooth::sendThrottles(
    double throttle_0,
    double throttle_1)
{
    SabertoothPacket packet_0 = _convertThrottle_0(throttle_0);
    SabertoothPacket packet_1 = _convertThrottle_1(throttle_1);

    serial_writer.writeSerialPacket(packet_0.command, packet_0.data);
    serial_writer.writeSerialPacket(packet_1.command, packet_1.data);
}

SingleSabertooth::SabertoothPacket SingleSabertooth::_convertThrottle_0(double throttle_0) const
{
    uint8_t mode = 0;
    if (throttle_0 < 0.)
        mode = 1;

    return SabertoothPacket(
        mode,
        std::clamp<int>(std::abs(throttle_0) * 127, 0, 127));
}

SingleSabertooth::SabertoothPacket SingleSabertooth::_convertThrottle_1(double throttle_1) const
{
    uint8_t mode = 4;
    if (throttle_1 < 0.)
        mode = 5;

    return SabertoothPacket(
        mode,
        std::clamp<int>(std::abs(throttle_1) * 127, 0, 127));
}
#endif

// ----------------------------------------------------------
// Dual Sabertooth
// ----------------------------------------------------------

DualSabertooth::DualSabertooth(
    boost::asio::io_service &io_srvc_in,
    const std::string &portname_0,
    const std::string &portname_1,
    unsigned int baudrate) : io_srvc(io_srvc_in),
                             saber_0(io_srvc, portname_0, baudrate),
                             saber_1(io_srvc, portname_1, baudrate) {};

void DualSabertooth::sendThrottles(
    double throttle_0,
    double throttle_1,
    double throttle_2,
    double throttle_3)
{
    saber_0.sendThrottles(throttle_0, throttle_1);
    saber_1.sendThrottles(throttle_2, throttle_3);
};

// ----------------------------------------------------------
// Sabertooth Subscriber Node
// ----------------------------------------------------------

SabertoothSubscriber::SabertoothSubscriber(
    boost::asio::io_service &io_srvc_in)
    : Node("sabertooth_node"), io_srvc(io_srvc_in), sabertooth_ptr(nullptr)
{

    // Pull Down Parameters from YAML
    declare_parameter<std::string>("portname_0", "/dev/ttyTHS1");
    declare_parameter<std::string>("portname_1", "/dev/ttyTHS2");
    declare_parameter<int32_t>("baudrate", 9600);

    get_parameter("portname_0", portname_0);
    get_parameter("portname_1", portname_1);
    get_parameter("baudrate", baudrate);

    // Configure Serial Connection
    sabertooth_ptr = std::make_unique<DualSabertooth>(
        io_srvc,
        portname_0,
        portname_1,
        static_cast<unsigned int>(baudrate));

    // The ROS Subscrription
    subscription_ = create_subscription<theo_msgs::msg::TheoMechanumCmd>(
        "thrtlcmd_topic",
        10,
        std::bind(
            &SabertoothSubscriber::serialCallback,
            this,
            std::placeholders::_1));
};

void SabertoothSubscriber::serialCallback(
    const theo_msgs::msg::TheoMechanumCmd::SharedPtr msg) const
{
    if (sabertooth_ptr)
    { // Check nullptr
        sabertooth_ptr->sendThrottles(
            msg->throttle_0,
            msg->throttle_1,
            msg->throttle_3, // based on wiring
            msg->throttle_2);
    }
};

// ----------------------------------------------------------
// Main
// ----------------------------------------------------------

int main(int argc, char *argv[])
{
    boost::asio::io_service io;
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SabertoothSubscriber>(io));
    rclcpp::shutdown();
    return 0;
}