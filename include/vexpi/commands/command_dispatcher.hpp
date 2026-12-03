#pragma once

#include "vexpi/protocol/command_packet.hpp"

#include <functional>
#include <map>
#include <string>

namespace vexpi
{

enum class CommandResult { ok, invalidArguments, unsupported };

class CommandDispatcher
{
  public:
    using Handler = std::function<CommandResult(const packet::CommandRequest &)>;

    CommandDispatcher();

    // Register during setup. Handlers run on the polling thread and must return promptly.
    bool registerHandler(std::string name, Handler handler);
    CommandResult dispatch(const packet::CommandRequest &request) const;

  private:
    std::map<std::string, Handler, std::less<>> handlers_;
};

} // namespace vexpi
