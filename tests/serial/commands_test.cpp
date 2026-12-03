#include "vexpi/commands/command_poller.hpp"
#include "vexpi/serial/packet_sender.hpp"

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>

namespace
{
using namespace std::chrono_literals;

std::size_t ackPrefixSize = 0;

void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

struct UserPort
{
    char directory[32] = "/tmp/vexpi-commands-XXXXXX";
    std::string path;
    int master = -1;

    UserPort()
    {
        check(::mkdtemp(directory) != nullptr, "create temp directory");
        path = std::string(directory) + "/user-port";
    }

    ~UserPort()
    {
        unplug();
        ::rmdir(directory);
    }

    void plug()
    {
        master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        check(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0, "create PTY");
        const char *slave = ::ptsname(master);
        check(slave && ::symlink(slave, path.c_str()) == 0, "link PTY");
    }

    void unplug()
    {
        if (master >= 0)
            ::close(master);
        master = -1;
        ::unlink(path.c_str());
    }

    void send(const std::string &bytes) const
    {
        check(::write(master, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()),
              "write Brain input");
    }

    std::string receive() const
    {
        char bytes[512];
        const auto count = ::read(master, bytes, sizeof(bytes));
        if (count >= 0)
            return std::string(bytes, static_cast<std::size_t>(count));
        check(errno == EAGAIN || errno == EWOULDBLOCK, "read Pi output");
        return {};
    }
};

void pollFor(vexpi::CommandPoller &commands, std::chrono::milliseconds duration)
{
    const auto deadline = std::chrono::steady_clock::now() + duration;
    do
    {
        commands.poll();
        std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
}

std::string receiveUntil(vexpi::CommandPoller &commands, const UserPort &port, std::size_t size,
                         std::chrono::milliseconds timeout = 500ms)
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::string output;
    do
    {
        commands.poll();
        output += port.receive();
        if (output.size() >= size)
            break;
        std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return output;
}

std::uint64_t probeConnection(vexpi::PacketSender &sender, const UserPort &port)
{
    port.send("?");
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    do
    {
        char bytes[64];
        const auto received = sender.tryRead(bytes, sizeof(bytes));
        if (received)
        {
            check(received->size == 1 && bytes[0] == '?', "read only the connection probe");
            return received->connection;
        }
        std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("no response to connection probe");
}

void testAckBackpressure()
{
    UserPort port;
    port.plug();
    vexpi::PacketSender sender(port.path);
    vexpi::CommandPoller commands(sender);
    commands.poll();
    const auto connection = probeConnection(sender, port);
    const int slave = ::open(port.path.c_str(), O_RDWR | O_NOCTTY);
    check(slave >= 0, "open PTY for output flow control");

    const std::string pose = "O,1.000,2.000,3.000\n";
    check(::tcflow(slave, TCOOFF) == 0, "pause all ACK output");
    port.send("C,PING,50\n");
    pollFor(commands, 20ms);
    check(port.receive().empty(), "zero-byte ACK timeout leaves the peer output empty");
    check(::tcflow(slave, TCOON) == 0, "resume output after ACK timeout");
    check(sender.send(pose), "send a pose immediately after a zero-byte ACK timeout");
    check(receiveUntil(commands, port, pose.size()) == pose, "receive a clean pose on the open connection");
    check(probeConnection(sender, port) == connection, "zero-byte ACK timeout preserves the connection");

    ackPrefixSize = 4;
    port.send("C,PING,51\n");
    pollFor(commands, 20ms);
    check(ackPrefixSize == 0 && port.receive() == "A,51", "write only the ACK prefix before the timeout");
    port.send("C,PING,52\n");
    pollFor(commands, 20ms);
    check(port.receive().empty(), "another zero-byte timeout preserves the unfinished line");
    check(::tcflow(slave, TCOON) == 0, "resume output after partial ACK");
    check(sender.send(pose), "send a pose after partial ACK");
    check(receiveUntil(commands, port, pose.size() + 1) == "\n" + pose,
          "terminate the ACK prefix before the pose without replaying discarded ACKs");

    ackPrefixSize = 4;
    port.send("C,PING,53\n");
    pollFor(commands, 20ms);
    check(ackPrefixSize == 0 && port.receive() == "A,53", "write a second partial ACK");
    check(::tcflow(slave, TCOON) == 0, "resume before the next ACK");
    port.send("C,PING,54\n");
    check(receiveUntil(commands, port, 9) == "\nA,54,OK\n", "terminate the ACK prefix before a later ACK");
    check(probeConnection(sender, port) == connection, "partial ACK recovery preserves the connection");

    // Leave a partial write and request in progress when the peer disconnects.
    ackPrefixSize = 4;
    port.send("C,PING,55\nC,PING,");
    pollFor(commands, 20ms);
    check(ackPrefixSize == 0 && port.receive() == "A,55", "create an unfinished ACK before unplugging");
    ::close(slave);
    port.unplug();
    check(sender.trySend("A,56,OK\n", connection) == vexpi::PacketSender::WriteResult::dropped,
          "drop an ACK on actual I/O failure");
    port.plug();
    // Leave the sender untouched through the backoff. The next pose must open the replacement.
    std::this_thread::sleep_for(1100ms);
    check(sender.send(pose), "reconnect after the failed ACK write");
    check(receiveUntil(commands, port, pose.size()) == pose, "start the new connection with a clean pose");
    port.send("57\nC,PING,58\n");
    check(receiveUntil(commands, port, 8) == "A,58,OK\n", "discard partial input from the old connection");
    check(probeConnection(sender, port) != connection, "a real disconnect opens a new connection");
}
} // namespace

extern "C" ssize_t __real_write(int fd, const void *data, size_t size);

extern "C" ssize_t __wrap_write(int fd, const void *data, size_t size)
{
    const std::string_view bytes(static_cast<const char *>(data), size);
    if (ackPrefixSize == 0 || bytes.substr(0, 2) != "A,")
        return __real_write(fd, data, size);

    const auto prefix = std::exchange(ackPrefixSize, 0);
    check(prefix < size, "inject a partial ACK write");
    const auto count = __real_write(fd, data, prefix);
    check(count == static_cast<ssize_t>(prefix), "send the ACK prefix to the PTY");
    check(::tcflow(fd, TCOOFF) == 0, "block output after the ACK prefix");
    return count;
}

int main()
{
    UserPort port;
    port.plug();
    vexpi::PacketSender sender(port.path);
    vexpi::CommandDispatcher dispatcher;
    using vexpi::CommandResult;
    int accepted = 0;
    const auto testHandler = [&](const vexpi::packet::CommandRequest &request)
    {
        if (request.arguments != "sample")
            return CommandResult::invalidArguments;
        ++accepted;
        return CommandResult::ok;
    };
    check(dispatcher.registerHandler("TEST_ARGUMENT", testHandler), "register a test command");
    check(!dispatcher.registerHandler("PING", testHandler), "preserve the existing PING handler");
    check(!dispatcher.registerHandler("invalid name", testHandler), "reject invalid command names");
    vexpi::CommandPoller commands(sender, std::move(dispatcher));

    // Seed input processing flags that would rewrite or swallow bytes.
    const int slave = ::open(port.path.c_str(), O_RDWR | O_NOCTTY);
    termios tty{};
    check(slave >= 0 && ::tcgetattr(slave, &tty) == 0, "inspect PTY settings");
    tty.c_iflag = ICRNL | INLCR | ISTRIP | IXON | IXOFF;
    tty.c_lflag |= ICANON | ECHO;
    tty.c_oflag |= OPOST | ONLCR;
    check(::tcsetattr(slave, TCSANOW, &tty) == 0, "seed PTY settings");
    commands.poll(); // Connect without an outgoing pose.
    ::close(slave);

    port.send("C,PI");
    pollFor(commands, 20ms);
    check(port.receive().empty(), "partial command must wait for newline");
    port.send("NG,42\nC,PING,0\nC,PING,4294967295\nC,PING,007\n");
    const std::string validReplies = "A,42,OK\nA,0,OK\nA,4294967295,OK\nA,007,OK\n";
    check(receiveUntil(commands, port, validReplies.size()) == validReplies,
          "acknowledge split and batched commands in order");

    port.send("C,TEST_ARGUMENT,90,\nC,TEST_ARGUMENT,0091,sample\n");
    const std::string testReply = "A,0091,OK\n";
    check(receiveUntil(commands, port, testReply.size()) == testReply && accepted == 1,
          "dispatch a registered handler and acknowledge only an accepted request");

    std::string invalid = "\nPING,42\nC,PING\nC,PING,\nC,PING,-1\nC,PING,+1\nC,PING, 1\n"
                          "C,PING,1 \nC,PING,1x\nC,PING,4294967296\nC,PING,1,2\nC,PING,1,\nC,UNKNOWN,7\n"
                          "C,RESET_TRACKING,1\nC,SET_POSE,2,0,0,0\nC,GET_STATUS,3\nC,CALIBRATE_IMU,4\n"
                          "C,PING,3\r\nC,PING,4";
    invalid += '\0';
    invalid += "\nC,PING,";
    invalid += static_cast<char>(0xb5); // ISTRIP would turn this into ASCII '5'.
    invalid += "\n";
    port.send(invalid);
    pollFor(commands, 20ms);
    check(port.receive().empty(), "ignore malformed and unsupported lines");

    const std::string longestId(57, '0');
    port.send("C,PING," + longestId + "\nC,PING,0" + longestId + "\nC,PING,6\n");
    const std::string limitReplies = "A," + longestId + ",OK\nA,6,OK\n";
    check(receiveUntil(commands, port, limitReplies.size()) == limitReplies,
          "accept 64-byte lines and discard 65-byte lines");

    port.send(std::string(350, 'X') + "C,PING,8");
    pollFor(commands, 20ms);
    port.send("\nC,PING,9\n");
    check(receiveUntil(commands, port, 7) == "A,9,OK\n", "discard overflow through newline");

    const std::string pose = "O,1.000,2.000,3.000\n";
    auto poses = std::async(std::launch::async, [&]
    {
        for (int i = 0; i < 5; ++i)
        {
            check(sender.send(pose), "send concurrent pose");
            std::this_thread::sleep_for(5ms);
        }
    });
    port.send("C,PING,10\nC,PING,11\n");
    const std::string replies = "A,10,OK\nA,11,OK\n";
    std::string received = receiveUntil(commands, port, 5 * pose.size() + replies.size());
    poses.get();
    for (int i = 0; i < 5; ++i)
    {
        const auto position = received.find(pose);
        check(position != std::string::npos, "receive complete concurrent pose");
        received.erase(position, pose.size());
    }
    check(received == replies, "ACK and pose writes must preserve complete packets");

    port.send("C,PING,");
    pollFor(commands, 20ms);
    port.unplug();
    pollFor(commands, 20ms); // Detect the disconnect without a pose write.
    port.plug();
    // Reach the retry deadline and open the replacement before writing from the Brain.
    pollFor(commands, 1100ms);
    port.send("12\nC,PING,13\n");
    check(receiveUntil(commands, port, 8) == "A,13,OK\n", "clear partial command across reconnect");
    check(sender.send(pose), "send pose after reconnect");
    check(receiveUntil(commands, port, pose.size()) == pose, "receive pose after reconnect");

    testAckBackpressure();
}
