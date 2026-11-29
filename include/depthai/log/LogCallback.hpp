#pragma once

#include <functional>

#include "depthai/log/LogMessage.hpp"

namespace dai {

/**
 * Add a callback for the log messages of the host library, for example to write them to a file or a system log.
 * The library still prints them to the standard output.
 *
 * The callback gets the messages of the library logger ("depthai"), of each device host logger ("host", which also prints the
 * device logs) and of the host nodes ("ThreadedNode"). LogMessage::nodeIdName is the name of the logger, or for a device log the
 * name that the device sends. The level of each logger selects the messages: DEPTHAI_LEVEL for "depthai",
 * Device::setLogOutputLevel for "host" and ThreadedNode::setLogLevel for host nodes.
 * The callback can be called from many threads at the same time. A slow callback slows down the logging threads.
 * Exceptions from the callback are ignored. A log call inside the callback is not given to the callbacks again,
 * but a host node log call inside the callback is (a host node logger writes later, on its own thread).
 *
 * In Python, the callback runs on one thread of the library. Up to 10000 messages wait for it, and the next messages are not
 * given to it. removeLogCallback also discards the messages that wait. An exception from the callback goes to
 * sys.unraisablehook. The calls stop when the interpreter exits.
 *
 * @param callback Callback to call for each log message
 * @returns Id which can be used to later remove the callback
 */
int addLogCallback(const std::function<void(LogMessage)>& callback);

/**
 * Removes a callback that addLogCallback added. Waits until calls of the callback on other threads end,
 * so a callback can remove itself, but must not remove a callback that removes it at the same time.
 *
 * @param callbackId Id of callback to be removed
 * @returns True if callback was removed, false otherwise
 */
bool removeLogCallback(int callbackId);

}  // namespace dai
