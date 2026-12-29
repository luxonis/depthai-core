from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_design as checker


def found(source, path="src/example.cpp"):
    data = textwrap.dedent(source).encode()
    return [(problem.line, problem.rule, problem.function) for problem in checker.problems_in(path, data)]


class TimeAsNumberTests(unittest.TestCase):
    def test_number_parameters_with_a_time_name_in_public_headers(self):
        source = """\
            class Device {
              public:
                void setTimeout(int timeoutMs);
                void setExposure(std::uint32_t exposureTimeUs, float delay = 0.5f);
                bool isSynced(int64_t thresholdNs) const;
            };
            """
        self.assertEqual(
            found(source, "include/depthai/Device.hpp"),
            [
                (3, "time-as-number", "Device::setTimeout"),
                (4, "time-as-number", "Device::setExposure"),
                (4, "time-as-number", "Device::setExposure"),
                (5, "time-as-number", "Device::isSynced"),
            ],
        )

    def test_durations_and_other_numbers_pass(self):
        source = """\
            void wait(std::chrono::milliseconds timeout);
            void waitAny(std::optional<std::chrono::milliseconds> timeout = std::nullopt);
            void setMaxDetections(int maxDetections);
            void setNumFramesPool(int numFramesPool);
            void setPeriodic(bool periodic);
            """
        self.assertEqual(found(source, "include/depthai/Example.hpp"), [])

    def test_private_members_and_private_nested_classes_pass(self):
        source = """\
            class Gate {
              public:
                explicit Gate(std::chrono::milliseconds timeout);
              private:
                void recordCycle(double elapsedSeconds);
                class USBImpl {
                  public:
                    USBImpl(int timeout);
                };
            };
            struct Config {
                void setDelay(float delay);
            };
            """
        self.assertEqual(found(source, "include/depthai/Gate.hpp"), [(12, "time-as-number", "Config::setDelay")])

    def test_only_public_headers_are_checked(self):
        self.assertEqual(found("void setTimeout(int timeoutMs);\n", "src/Example.cpp"), [])


class CatchAllTests(unittest.TestCase):
    def test_catch_all_that_swallows_the_error(self):
        source = """\
            void Pipeline::stop() {
                try {
                    close();
                } catch(...) {
                    logger.error("Failed to close");
                }
            }
            """
        self.assertEqual(found(source), [(4, "catch-all-without-rethrow", "Pipeline::stop")])

    def test_rethrow_and_stored_exceptions_pass(self):
        source = """\
            void a() {
                try { f(); } catch(...) { cleanup(); throw; }
            }
            void b() {
                try { f(); } catch(...) { error = std::current_exception(); }
            }
            void c() {
                try { f(); } catch(const std::exception& e) { log(e.what()); }
            }
            """
        self.assertEqual(found(source), [])

    def test_destructors_and_main_pass(self):
        source = """\
            Device::~Device() {
                try { close(); } catch(...) {}
            }
            int main() {
                try { run(); } catch(...) { return 1; }
            }
            """
        self.assertEqual(found(source), [])

    def test_noexcept_functions_and_lambdas_are_checked(self):
        source = """\
            void Device::close() noexcept {
                try { stop(); } catch(...) {}
            }
            void Device::open() noexcept(false) {
                try { start(); } catch(...) {}
            }
            void spawn() {
                std::thread([]() noexcept {
                    try { run(); } catch(...) {}
                }).join();
                auto job = []() {
                    try { run(); } catch(...) {}
                };
            }
            """
        self.assertEqual(
            found(source),
            [
                (2, "catch-all-without-rethrow", "Device::close"),
                (5, "catch-all-without-rethrow", "Device::open"),
                (9, "catch-all-without-rethrow", "spawn"),
                (12, "catch-all-without-rethrow", "spawn"),
            ],
        )


class CallbackUnderLockTests(unittest.TestCase):
    def test_callbacks_called_while_a_lock_is_held(self):
        source = """\
            void Device::log(const LogMessage& msg) {
                std::unique_lock<std::mutex> l(logCallbackMapMtx);
                for(const auto& kv : logCallbackMap) {
                    const auto& cb = kv.second;
                    if(cb) cb(msg);
                }
            }
            void Queue::push(T value) {
                auto lock = std::scoped_lock(guard);
                pushCallback(value);
                this->listener(value);
            }
            void MessageQueue::callCallbacks(const std::shared_ptr<ADatatype>& message) {
                std::lock_guard<std::mutex> lock(callbacksMtx);
                for(auto& keyValue : callbacks) {
                    keyValue.second(name, message);
                }
            }
            void Telemetry::apply(const Properties& properties) {
                std::lock_guard<std::mutex> lock(mutex);
                for(const auto& callback : callbacks) (*callback)(properties);
            }
            """
        self.assertEqual(
            found(source),
            [
                (5, "callback-under-lock", "Device::log"),
                (10, "callback-under-lock", "Queue::push"),
                (11, "callback-under-lock", "Queue::push"),
                (16, "callback-under-lock", "MessageQueue::callCallbacks"),
                (21, "callback-under-lock", "Telemetry::apply"),
            ],
        )

    def test_callbacks_called_after_the_lock_is_released_pass(self):
        source = """\
            void Device::log(const LogMessage& msg) {
                std::vector<Callback> callbacks;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    callbacks = logCallbacks;
                }
                for(auto& cb : callbacks) cb(msg);
            }
            void Queue::push(T value) {
                std::unique_lock<std::mutex> lock(guard);
                auto callback = pushCallback;
                lock.unlock();
                callback(value);
            }
            """
        self.assertEqual(found(source), [])

    def test_a_lock_taken_again_after_unlock_is_held(self):
        source = """\
            bool Queue::push(T value) {
                std::unique_lock<std::mutex> lock(guard);
                lock.unlock();
                callback(BLOCKED);
                lock.lock();
                queue.push(value);
                callback(SUCCESS);
            }
            """
        self.assertEqual(found(source), [(7, "callback-under-lock", "Queue::push")])

    def test_a_deferred_lock_is_held_only_after_lock(self):
        source = """\
            void Queue::push(T value) {
                std::unique_lock<std::mutex> lock(guard, std::defer_lock);
                callback(BLOCKED);
                lock.lock();
                callback(SUCCESS);
            }
            """
        self.assertEqual(found(source), [(5, "callback-under-lock", "Queue::push")])

    def test_registration_types_and_deferred_lambdas_pass(self):
        source = """\
            void Device::reconnect() {
                auto restore = [this]() {
                    std::lock_guard<std::mutex> lock(infoMutex);
                    info = previous;
                };
                if(reconnectionCallback) reconnectionCallback(Status::RECONNECTING);
            }
            void Device::setup() {
                std::lock_guard<std::mutex> lock(mutex);
                addCallback(cb);
                setLogCallback(cb);
                auto handler = CalibrationHandler(data);
                worker = std::thread([this]() { callback(1); });
            }
            """
        self.assertEqual(found(source), [])


class ChangedLineTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        source = "void Queue::push(T value) {\n    std::lock_guard<std::mutex> lock(guard);\n    queue.push(value);\n    callback(value);\n}\n"
        (self.root / "src").mkdir()
        (self.root / "src/Queue.cpp").write_text(source)

    def tearDown(self):
        self.directory.cleanup()

    def test_a_change_of_the_call_or_the_lock_line_reports_the_problem(self):
        for lines in ({4}, {2}):
            problems, count, _ = checker.find_problems(self.root, {"src/Queue.cpp": lines}, {})
            self.assertEqual([(problem.line, problem.rule) for problem in problems], [(4, "callback-under-lock")])
            self.assertEqual(count, 1)

    def test_a_change_of_another_line_passes(self):
        problems, _, _ = checker.find_problems(self.root, {"src/Queue.cpp": {3}}, {})
        self.assertEqual(problems, [])

    def test_exceptions_use_path_function_and_rule(self):
        exceptions = {"src/Queue.cpp|Queue::push|callback-under-lock": "the callback only counts the items"}
        problems, _, unused = checker.find_problems(self.root, {"src/Queue.cpp": None}, exceptions)
        self.assertEqual(problems, [])
        self.assertEqual(unused, [])

    def test_keys_that_match_no_problem_are_unused(self):
        exceptions = {
            "src/Queue.cpp|Queue::push|callback-under-lock": "the callback only counts the items",
            "src/Queue.cpp|Queue::pop|callback-under-lock": "no such problem",
            "src/Gone.cpp|Gone::run|catch-all-without-rethrow": "the file does not exist",
            "src/Other.cpp|Other::run|catch-all-without-rethrow": "the file was not checked",
        }
        (self.root / "src/Other.cpp").write_text("void Other::run() {}\n")
        _, _, unused = checker.find_problems(self.root, {"src/Queue.cpp": {3}}, exceptions)
        self.assertEqual(unused, ["src/Gone.cpp|Gone::run|catch-all-without-rethrow", "src/Queue.cpp|Queue::pop|callback-under-lock"])

    def test_exceptions_need_a_reason(self):
        (self.root / "ci").mkdir()
        (self.root / checker.EXCEPTIONS).write_text(json.dumps({"src/Queue.cpp|Queue::push|callback-under-lock": " "}))
        with self.assertRaises(ValueError):
            checker.load_exceptions(self.root)

    def test_tests_examples_and_vendor_code_are_not_checked(self):
        for path in ("tests/src/a.cpp", "examples/cpp/a.cpp", "device/rvc4/src/vendor/a.cpp", "bindings/python/src/a.cpp"):
            self.assertFalse(checker.checked(path), path)
        for path in ("src/a.cpp", "include/depthai/a.hpp", "device/rvc4/src/camera/a.cpp"):
            self.assertTrue(checker.checked(path), path)


class CommandLineTests(unittest.TestCase):
    def setUp(self):
        environment = patch.dict(os.environ, {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1", "GITHUB_ACTIONS": "false"})
        environment.start()
        self.addCleanup(environment.stop)
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.git("init", "-q")
        self.write("src/a.cpp", "void a() {\n    try { f(); } catch(...) {}\n}\nvoid b() {}\n")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        self.git("tag", "base")

    def tearDown(self):
        self.directory.cleanup()

    def git(self, *args):
        subprocess.run(
            ["git", "-C", str(self.root), "-c", "init.defaultBranch=main", "-c", "user.name=test", "-c", "user.email=test@example.com",
             "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false", "-c", "core.hooksPath=/dev/null",
             "-c", "maintenance.auto=false", "-c", "gc.auto=0", *args],
            check=True,
            capture_output=True,
        )

    def write(self, path, text):
        file = self.root / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)

    def run_checker(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = checker.main(list(args), root=self.root)
        return code, out.getvalue(), err.getvalue()

    def test_old_problems_pass_and_new_problems_fail(self):
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 0, out)
        self.write("src/a.cpp", "void a() {\n    try { f(); } catch(...) {}\n}\nvoid b() {\n    try { g(); } catch(...) {}\n}\n")
        code, out, err = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertIn("src/a.cpp:5:18: catch-all-without-rethrow in b:", out)
        self.assertNotIn("src/a.cpp:2:", out)
        self.assertIn('"src/a.cpp|b|catch-all-without-rethrow": "<reason>"', err)

    def test_paths_check_all_lines(self):
        code, out, _ = self.run_checker(str(self.root / "src"))
        self.assertEqual(code, 1)
        self.assertIn("src/a.cpp:2:18: catch-all-without-rethrow in a:", out)

    def test_an_unused_key_fails_a_paths_run_and_warns_a_changed_lines_run(self):
        self.write("src/a.cpp", "void a() {}\n")
        self.write(checker.EXCEPTIONS, json.dumps({"src/a.cpp|a|catch-all-without-rethrow": "old reason"}))
        code, _, err = self.run_checker(str(self.root / "src"))
        self.assertEqual(code, 1)
        self.assertIn("error: ci/design_exceptions.json: the key src/a.cpp|a|catch-all-without-rethrow matches no problem", err)
        code, _, err = self.run_checker("--base", "base")
        self.assertEqual(code, 0)
        self.assertIn("warning: ci/design_exceptions.json: the key src/a.cpp|a|catch-all-without-rethrow matches no problem", err)

    def test_github_actions_gets_annotations(self):
        with patch.dict(os.environ, {"GITHUB_ACTIONS": "true"}):
            _, out, _ = self.run_checker(str(self.root / "src"))
        self.assertIn("::error file=src/a.cpp,line=2,col=18,title=Design lint (catch-all-without-rethrow)::", out)

    def test_errors_exit_with_two(self):
        code, _, err = self.run_checker("--base", "no-such-ref")
        self.assertEqual(code, 2)
        self.assertIn("git failed", err)


if __name__ == "__main__":
    unittest.main()
