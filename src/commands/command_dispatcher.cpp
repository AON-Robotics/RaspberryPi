#include "vexpi/commands/command_dispatcher.hpp"

#include <utility>

namespace vexpi
{
namespace
{

CommandResult ping(const packet::CommandRequest &request)
{
    return request.arguments ? CommandResult::invalidArguments : CommandResult::ok;
}

} // namespace

CommandDispatcher::CommandDispatcher() : handlers_{{"PING", ping}} {}

bool CommandDispatcher::registerHandler(std::string name, Handler handler)
{
    return packet::isCommandName(name) && handler &&
           handlers_.try_emplace(std::move(name), std::move(handler)).second;
}

CommandResult CommandDispatcher::dispatch(const packet::CommandRequest &request) const
{
    const auto handler = handlers_.find(request.name);
    if (handler == handlers_.end())
        return CommandResult::unsupported;
    return handler->second(request);
}

} // namespace vexpi
