// Local PCM worker. A successful SDK write is an acceptance receipt.
#include <g1_velocity_bridge/g1_speaker.hpp>
#include <nlohmann/json.hpp>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <set>
#include <unistd.h>

namespace {
using Json = nlohmann::json;

class Stream {
 public:
  explicit Stream(std::string interface)
      : dry_(interface.empty()), speaker_(std::move(interface), "g1_nav_duplex") {}

  ~Stream() { try { speaker_.stop(); } catch (...) {} }

  Json apply(const Json& request) {
    const auto op = request.at("op").get<std::string>();
    const auto id = request.at("response_id").get<std::string>();
    if (id.empty() || id.size() > 128 || id.find('\0') != std::string::npos)
      throw std::runtime_error("Invalid response ID");
    if (op == "pcm") {
      const auto& seq = request.at("seq");
      const auto& bytes = request.at("pcm");
      if (!seq.is_number_unsigned() || !bytes.is_array() || bytes.empty() || bytes.size() > 640 || bytes.size() % 2)
        throw std::runtime_error("Expected one bounded PCM16 frame");
      if (retired_.count(id) || (!active_.empty() && active_ != id) || seq != next_seq_)
        throw std::runtime_error("Unexpected reply or PCM sequence");
      std::vector<uint8_t> pcm;
      pcm.reserve(bytes.size());
      for (const auto& sample : bytes) {
        if (!sample.is_number_integer() || sample < 0 || sample > 255)
          throw std::runtime_error("Invalid PCM byte");
        pcm.push_back(sample.get<uint8_t>());
      }
      if (active_.empty()) {
        if (!dry_) speaker_.prepare();
        active_ = id;
      }
      if (!dry_) speaker_.write(id, pcm);
      ++next_seq_;
      samples_ += pcm.size() / 2;
    } else if ((op == "stop" || op == "finish") && !active_.empty() && active_ == id) {
      if (op == "stop" && !dry_) speaker_.stop();
      const auto submitted = samples_;
      retired_.insert(id);
      active_.clear();
      next_seq_ = samples_ = 0;
      return result(id, op, submitted);
    } else {
      throw std::runtime_error("No matching PCM stream for the request");
    }
    return result(id, op, samples_);
  }

 private:
  Json result(const std::string& id, const std::string& op, size_t submitted) const {
    return {{"ok", true}, {"response_id", id}, {"op", op}, {"submitted_samples", submitted}, {"dry_run", dry_}};
  }

  bool dry_;
  g1_velocity_bridge::G1Speaker speaker_;
  std::string active_;
  std::set<std::string> retired_;
  size_t next_seq_ = 0, samples_ = 0;
};
}  // namespace

int main(int argc, char** argv) {
  std::string interface;
  if (argc == 3 && std::string(argv[1]) == "--live" && *argv[2]) {
    interface = argv[2];
  } else if (!(argc == 2 && std::string(argv[1]) == "--dry-run")) {
    std::cerr << "Usage: nav_duplex_pcm_audio --dry-run | --live NETWORK_INTERFACE\n";
    return 2;
  }
  // SDK diagnostics may write to stdout. Preserve the pipe for JSON only.
  const int reply_fd = dup(STDOUT_FILENO);
  if (reply_fd == -1 || dup2(STDERR_FILENO, STDOUT_FILENO) == -1) return 1;
  // Return through the speaker destructor if the controller abandons the pipe.
  std::signal(SIGPIPE, SIG_IGN);
  std::unique_ptr<std::FILE, decltype(&std::fclose)> replies(fdopen(reply_fd, "w"), &std::fclose);
  if (!replies) return 1;
  Stream stream(interface);
  for (std::string line; std::getline(std::cin, line);) {
    Json result;
    try {
      if (line.size() > 8192) throw std::runtime_error("PCM message too long");
      result = stream.apply(Json::parse(line));
    } catch (const std::exception& err) {
      result = {{"ok", false}, {"message", err.what()}};
    }
    if (std::fprintf(replies.get(), "%s\n", result.dump().c_str()) < 0 || std::fflush(replies.get()) != 0) return 1;
  }
}
