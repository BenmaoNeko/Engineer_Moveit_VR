#pragma once

#include <linux/can.h>

#include <optional>
#include <string>

namespace rcia_engineer_chassis
{

class DjiCanTransport
{
public:
  DjiCanTransport() = default;
  ~DjiCanTransport();

  DjiCanTransport(const DjiCanTransport &) = delete;
  DjiCanTransport & operator=(const DjiCanTransport &) = delete;

  bool open(const std::string & interface_name, std::string * error_message = nullptr);
  void close();
  bool isOpen() const;

  bool send(const can_frame & frame, std::string * error_message = nullptr);
  std::optional<can_frame> receiveNonBlocking(std::string * error_message = nullptr);

private:
  int socket_fd_{-1};
};

}  // namespace rcia_engineer_chassis
