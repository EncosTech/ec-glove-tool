#include <algorithm>
#include <atomic>
#include <cstdio>
#include <ftxui/component/app.hpp>
#include <ftxui/component/component.hpp>
#include <ftxui/component/event.hpp>
#include <ftxui/component/loop.hpp>
#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/terminal.hpp>
#include <functional>
#include <future>
#include <iomanip>
#include <sstream>
#include <thread>

#include "cli_args.h"
#include "soem_master.h"
#include "stream/session.h"
#include "terminal.h"

namespace ec_glove::app {
namespace {
using namespace ftxui;

class Gate final : public ComponentBase {
public:
  Gate(Component child, std::function<bool()> disabled) : child_(std::move(child)), disabled_(std::move(disabled)) {
    Add(child_);
  }
  bool Focusable() const override { return !disabled_() && child_->Focusable(); }
  bool OnEvent(Event event) override { return !disabled_() && ChildAt(0)->OnEvent(std::move(event)); }
  Element OnRender() override {
    auto element = ChildAt(0)->Render();
    return disabled_() ? element | dim : element;
  }

private:
  Component child_;
  std::function<bool()> disabled_;
};

Component Gated(Component child, std::function<bool()> disabled) {
  return Make<Gate>(std::move(child), std::move(disabled));
}

struct HandForm {
  bool enabled{false};
  int version{1};
  std::vector<std::string> versions{"V1", "V2"};
  std::vector<std::string> adapters{"Select adapter"};
  int adapter{0};
  std::vector<std::string> slaves{"Select slave"};
  std::vector<std::uint16_t> slave_ids{0};
  int slave{0};
  stream::Outputs outputs;
  stream::HandConfig previous;

  stream::HandConfig Config() const {
    return {enabled, version == 0 ? "v1" : "v2", adapter == 0 ? "" : adapters.at(adapter), slave_ids.at(slave),
            outputs};
  }
};

InputOption SingleLine() {
  auto options = InputOption::Default();
  options.multiline = false;
  return options;
}

Component Choice(const std::vector<std::string>* entries, int* selected) {
  auto options = MenuOption::Toggle();
  options.entries_option.transform = [](const EntryState& state) {
    auto element = text(std::string(state.active ? "(*) " : "( ) ") + state.label);
    element |= state.active ? (bold | color(Color::Green)) : dim;
    // Focus/hover never uses reverse video or the selected option's color.
    if (state.focused)
      element |= underlined;
    return element;
  };
  return Menu(entries, selected, std::move(options));
}

int RunTui() {
  stream::Session session;
  auto screen = App::Fullscreen();
  screen.ForceHandleCtrlC(false);  // The event handler below owns Ctrl+C.
  std::array<HandForm, 2> forms;
  std::array<Component, 2> panels;
  Components navigation;
  std::string ip = "127.0.0.1";
  std::string port = "8080";
  std::string frequency = "100";
  std::vector<std::string> protocols{"TCP", "UDP"};
  int protocol = 0;
  int target_frequency = 100;
  std::string notice;
  stream::Status status;
  std::atomic_bool cancel{false};
  using Completion = std::function<void()>;
  std::future<Completion> job;
  bool quitting = false;
  const auto busy = [&] { return job.valid(); };
  const auto locked = [&] { return busy() || status.active; };
  const auto launch = [&](std::function<Completion()> work, const std::string& message) {
    if (busy())
      return;
    cancel = false;
    notice = message;
    job = std::async(std::launch::async, std::move(work));
  };
  const auto refresh_adapters = [&](std::size_t hand) {
    if (locked())
      return;
    auto& form = forms[hand];
    const auto old = form.Config().adapter;
    form.adapters = {"Select adapter"};
    form.adapter = 0;
    for (const auto& adapter : SoemMaster::ListInterfaces()) {
      form.adapters.push_back(adapter.name);
      if (adapter.name == old)
        form.adapter = static_cast<int>(form.adapters.size() - 1);
    }
  };
  for (std::size_t hand = 0; hand < 2; ++hand) {
    refresh_adapters(hand);
    auto& form = forms[hand];
    const auto unavailable = [&, hand] { return locked() || !forms[hand].enabled; };
    auto enable = Gated(Checkbox("Enabled", &form.enabled), locked);
    auto version = Gated(Choice(&form.versions, &form.version), unavailable);
    auto adapter = Gated(Dropdown(&form.adapters, &form.adapter), unavailable);
    auto adapters = Gated(Button("Scan adapters", [&, hand] { refresh_adapters(hand); }), unavailable);
    auto slave = Gated(Dropdown(&form.slaves, &form.slave), unavailable);
    auto scan = Gated(Button("Scan slaves",
                             [&, hand] {
                               const auto config = forms[hand].Config();
                               if (config.adapter.empty()) {
                                 notice = "Select an adapter first.";
                                 return;
                               }
                               launch(
                                   [&, hand, config] {
                                     std::vector<SoemSlaveInfo> found;
                                     const auto result = SoemMaster::Scan(config.adapter, found);
                                     return [&, hand, found, result] {
                                       auto& target = forms[hand];
                                       const auto old_slave = target.Config().slave;
                                       target.slaves = {"Select slave"};
                                       target.slave_ids = {0};
                                       target.slave = 0;
                                       for (const auto& item : found) {
                                         if (!IsGloveSlave(item))
                                           continue;
                                         target.slave_ids.push_back(item.slave_id);
                                         target.slaves.push_back(std::to_string(item.slave_id) + ": " + item.name);
                                         if (item.slave_id == old_slave)
                                           target.slave = static_cast<int>(target.slave_ids.size() - 1);
                                       }
                                       notice = result ? "Scan complete. Select a glove slave."
                                                       : "Scan failed: " + result.message;
                                     };
                                   },
                                   "Scanning slaves...");
                             }),
                      unavailable);
    auto angles = Gated(Checkbox("Raw encoder angles", &form.outputs.angles), unavailable);
    auto delta = Gated(Checkbox("Relative joint angles", &form.outputs.delta), unavailable);
    auto mediapipe = Gated(Checkbox("MediaPipe landmarks", &form.outputs.mediapipe), unavailable);
    auto zero = Gated(Button(
                          "Capture zero pose",
                          [&, hand] {
                            const auto config = forms[hand].Config();
                            launch(
                                [&, hand, config] {
                                  const auto result = session.Capture(hand, config, cancel);
                                  return [&, result] { notice = result ? "" : result.message; };
                                },
                                "Reading the reference pose. Please hold still...");
                          },
                          ButtonOption::Border()),
                      unavailable);
    auto outputs = Container::Vertical({angles, delta, mediapipe});
    auto controls = Container::Vertical({enable, version, Container::Horizontal({adapter, adapters}),
                                         Container::Horizontal({slave, scan}), outputs, zero});
    for (const auto& control : {enable, version, adapter, adapters, slave, scan, angles, delta, mediapipe, zero})
      navigation.push_back(control);
    panels[hand] = Renderer(controls, [&, hand, enable, version, adapter, adapters, slave, scan, angles, delta,
                                       mediapipe, zero] {
      return window(text(hand == 0 ? "Left hand" : "Right hand") | bold,
                    vbox({enable->Render(), hbox({text("Glove version: "), version->Render()}),
                          hbox({text("Adapter "), adapter->Render() | size(WIDTH, EQUAL, 20), adapters->Render()}),
                          hbox({text("Slave   "), slave->Render() | size(WIDTH, EQUAL, 20), scan->Render()}),
                          window(text("Output data"), vbox({angles->Render(), delta->Render(), mediapipe->Render()})),
                          window(text("Relative-angle zero capture"),
                                 vbox({hbox({zero->Render(), filler()}),
                                       text(status.zero_ready[hand] ? "Status: Captured" : "Status: Not captured")})),
                          paragraph(status.hands[hand])})) |
             flex;
    });
  }
  auto ip_input = Gated(Input(&ip, "Target IPv4", SingleLine()), locked);
  auto port_input = Gated(Input(&port, "Port", SingleLine()), locked);
  auto protocol_input = Gated(Choice(&protocols, &protocol), locked);
  auto rate_input = Gated(Input(&frequency, "1–1000", SingleLine()), locked);
  auto connect = Gated(Button("Connect",
                              [&] {
                                const auto parsed_port = ParsePort(port);
                                const auto parsed_rate = ParseSlaveId(frequency);
                                if (!parsed_port || !parsed_rate || *parsed_rate > 1000) {
                                  notice = "Port must be 1–65535; frequency must be an integer from 1–1000 Hz.";
                                  return;
                                }
                                stream::Config config;
                                config.hands = {{forms[0].Config(), forms[1].Config()}};
                                config.ip = ip;
                                config.port = *parsed_port;
                                config.tcp = protocol == 0;
                                config.frequency = *parsed_rate;
                                const auto result = session.Start(config);
                                if (result) {
                                  target_frequency = config.frequency;
                                  notice.clear();
                                } else {
                                  notice = result.message;
                                }
                                status = session.GetStatus();
                              }),
                       locked);
  auto disconnect = Gated(Button("Disconnect",
                                 [&] {
                                   launch(
                                       [&] {
                                         const Result stopped = session.Stop();
                                         return [&, stopped] { notice = stopped.message; };
                                       },
                                       "Disconnecting...");
                                 }),
                          [&] { return busy() || !status.active; });
  const auto quit = [&] {
    cancel = true;
    quitting = true;
    screen.Exit();
  };
  auto exit = Button("Quit (Esc)", quit);
  for (const auto& control : {ip_input, port_input, protocol_input, rate_input, connect, disconnect, exit})
    navigation.push_back(control);
  auto network = Container::Vertical({ip_input, port_input, protocol_input, rate_input});
  auto buttons = Container::Horizontal({connect, disconnect, exit});
  auto hands = Container::Horizontal({panels[0], panels[1]});
  auto root = Container::Vertical({hands, network, buttons});
  auto renderer = Renderer(root, [&] {
    std::ostringstream rates;
    rates << "Target: " << target_frequency << " Hz; actual: " << std::fixed << std::setprecision(1)
          << status.actual_frequency << " Hz";
    const bool slow = status.active && status.actual_frequency < 0.9 * target_frequency;
    auto hand_layout = Terminal::Size().dimx < 100 ? vbox({panels[0]->Render(), panels[1]->Render()})
                                                   : hbox({panels[0]->Render(), panels[1]->Render()});
    auto network_layout = window(
        text("Network connection"),
        vbox({hbox({text("Target IP:    "), ip_input->Render() | flex}),
              hbox({text("Port:         "), port_input->Render() | size(WIDTH, EQUAL, 7)}),
              hbox({text("Protocol:     "), protocol_input->Render()}),
              hbox({text("Frequency:    "), rate_input->Render() | size(WIDTH, EQUAL, 6), text(" Hz (1–1000)")})}));
    Elements contents = {text("EcGlove Dual-hand Data Client") | bold | center,
                         vbox({hand_layout, network_layout}) | vscroll_indicator | frame | flex,
                         separator(),
                         buttons->Render(),
                         paragraph("Network: " + status.network),
                         text(rates.str() + (slow ? " (below target)" : ""))};
    if (!notice.empty())
      contents.push_back(paragraph(notice));
    return vbox(std::move(contents));
  });
  auto application = CatchEvent(renderer, [&](Event event) {
    // Nested containers wrap Tab locally; traverse the complete form so
    // keyboard users can leave either hand and reach the network controls.
    if (event == Event::Tab || event == Event::TabReverse) {
      int selected = -1;
      const int count = static_cast<int>(navigation.size());
      for (int i = 0; i < count; ++i)
        if (navigation[i]->Focused())
          selected = i;
      const int direction = event == Event::Tab ? 1 : -1;
      for (int step = 1; step <= count; ++step) {
        const int index = (selected + direction * step + 2 * count) % count;
        if (navigation[index]->Focusable()) {
          navigation[index]->TakeFocus();
          break;
        }
      }
      return true;
    }
    if (event == Event::Escape || event == Event::CtrlC) {
      quit();
      return true;
    }
    return false;
  });
  Result stopped;
  {
    Loop loop(&screen, application);
    auto redraw = stream::Clock::now();
    while (!loop.HasQuitted() && !quitting) {
      if (job.valid() && job.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        try {
          job.get()();
        } catch (const std::exception& error) {
          notice = std::string("Operation failed: ") + error.what();
        }
      }
      status = session.GetStatus();
      for (std::size_t hand = 0; hand < 2; ++hand) {
        auto current = forms[hand].Config();
        if (!stream::SameTarget(current, forms[hand].previous) || (!current.enabled && forms[hand].previous.enabled)) {
          session.InvalidateReference(hand);
          if (current.adapter != forms[hand].previous.adapter) {
            forms[hand].slaves = {"Select slave"};
            forms[hand].slave_ids = {0};
            forms[hand].slave = 0;
            current = forms[hand].Config();
          }
        }
        forms[hand].previous = current;
      }
      if (stream::Clock::now() >= redraw) {
        screen.PostEvent(Event::Custom);
        redraw = stream::Clock::now() + std::chrono::milliseconds(100);
      }
      loop.RunOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // FTXUI can re-raise SIGINT/SIGTERM when Loop is destroyed. Finish any
    // capture or disconnect and return all buses to PRE_OP before then.
    cancel = true;
    if (job.valid()) {
      try {
        job.get()();
        if (!notice.empty())
          std::fprintf(stderr, "%s\n", notice.c_str());
      } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
      }
    }
    stopped = session.Stop();
  }
  if (!stopped) {
    std::fprintf(stderr, "master stop failed: %s\n", stopped.message.c_str());
    return 3;
  }
  return 0;
}
}  // namespace

int RunStream(Args args) {
  if (args.TakeFlag("--help")) {
    std::printf(
        "usage: ec-glove-tool stream\n"
        "  Interactive dual-glove TCP/UDP client. Frequency: 1–1000 Hz (default 100).\n"
        "  Actual rate depends on sampling, MediaPipe and network performance.\n"
        "  All selected outputs in each hand frame use the same sample.\n"
        "  Delta zero references are memory-only; no firmware calibration or YAML writes.\n");
    return 0;
  }
  if (!args.Empty()) {
    std::fprintf(stderr, "usage: ec-glove-tool stream (configure devices and target in the TUI)\n");
    return 1;
  }
  if (!IsTerminal(stdin) || !IsTerminal(stdout)) {
    std::fprintf(stderr, "stream requires an interactive terminal (try stream --help)\n");
    return 1;
  }
  return RunTui();
}
}  // namespace ec_glove::app
