#include "rcia_engineer_chassis/dji_can_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace rcia_engineer_chassis
{
namespace
{

void setError(std::string * error_message, const std::string & prefix)
{
  if (error_message != nullptr) {
    *error_message = prefix + ": " + strerror(errno);
  }
}

}  // namespace

DjiCanTransport::~DjiCanTransport()
{
  close();
}

bool DjiCanTransport::open(const std::string & interface_name, std::string * error_message)
{
  close();

  socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    setError(error_message, "socket(PF_CAN)");
    return false;
  }

  int recv_own_msgs = 0;
  setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &recv_own_msgs, sizeof(recv_own_msgs));

  ifreq ifr{};
  strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1U);
  if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    setError(error_message, "SIOCGIFINDEX " + interface_name);
    close();
    return false;
  }

  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = ifr.ifr_ifindex;
  if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
    setError(error_message, "bind " + interface_name);
    close();
    return false;
  }

  const int flags = fcntl(socket_fd_, F_GETFL, 0);
  if (flags < 0 || fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
    setError(error_message, "fcntl O_NONBLOCK");
    close();
    return false;
  }

  return true;
}

void DjiCanTransport::close()
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool DjiCanTransport::isOpen() const
{
  return socket_fd_ >= 0;
}

bool DjiCanTransport::send(const can_frame & frame, std::string * error_message)
{
  if (socket_fd_ < 0) {
    if (error_message != nullptr) {
      *error_message = "CAN socket is not open";
    }
    return false;
  }

  const ssize_t written = write(socket_fd_, &frame, sizeof(frame));
  if (written != static_cast<ssize_t>(sizeof(frame))) {
    setError(error_message, "write CAN frame");
    return false;
  }
  return true;
}

std::optional<can_frame> DjiCanTransport::receiveNonBlocking(std::string * error_message)
{
  if (socket_fd_ < 0) {
    if (error_message != nullptr) {
      *error_message = "CAN socket is not open";
    }
    return std::nullopt;
  }

  can_frame frame{};
  const ssize_t read_bytes = read(socket_fd_, &frame, sizeof(frame));
  if (read_bytes == static_cast<ssize_t>(sizeof(frame))) {
    return frame;
  }

  if (read_bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return std::nullopt;
  }

  if (read_bytes < 0) {
    setError(error_message, "read CAN frame");
  } else if (error_message != nullptr) {
    *error_message = "short CAN frame read";
  }
  return std::nullopt;
}

}  // namespace rcia_engineer_chassis
