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
 * A device log message also goes to the callbacks of Device::addLogCallback, so a program that uses both gets it twice.
 * The log of the XLink library (XLINK_LEVEL) and a few messages that the library writes directly to the standard output or
 * error do not reach the callback.
 *
 * The callback can be called from many threads at the same time. A slow callback slows down the logging threads.
 * The host nodes log through one thread with a queue of 8192 messages: while a callback blocks that thread, the log calls
 * of all host nodes block when the queue is full. Exceptions from the callback are ignored. A log call inside the callback
 * is not given to the callbacks again. Do not log through a host node logger inside the callback: the callback can run on the
 * host node log thread, which then waits for its own full queue, and all host node logging stops.
 *
 * In Python, the callback runs on one thread of the library. Up to 10000 messages wait for it, and the next messages are not
 * given to it. removeLogCallback also discards the messages that wait. An exception from the callback goes to
 * sys.unraisablehook. When the interpreter exits, the callback gets the messages that wait for about 1 second, plus the time
 * of a call that is in progress, and then the calls stop. The messages that still wait then are not given to it. A host node
 * logs on its own thread, so its last messages before the exit often arrive after that and are not given to it.
 * A child process made with os.fork() keeps the callbacks, without the messages that waited in the parent.
 *
 * @param callback Callback to call for each log message
 * @returns Id which can be used to later remove the callback
 */
int addLogCallback(const std::function<void(LogMessage)>& callback);

/**
 * Removes a callback that addLogCallback added. Waits until calls of the callback on other threads end,
 * so a callback can remove itself, but must not remove a callback that removes it at the same time.
 * It can also be called in the destructor of a global object.
 *
 * @param callbackId Id of callback to be removed
 * @returns True if callback was removed, false otherwise
 */
bool removeLogCallback(int callbackId);

}  // namespace dai
