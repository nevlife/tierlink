// Two links between a vehicle and a server router, both through freeze_proxy.py, at 50 Hz on a
// best-effort and a reliable key. Prints each send ("tx <seq> <ms>") and each arrival at the
// server ("rx <key> <seq> <ms>").
//   dual_link multilink <port_a> <port_b> <seconds>   one router session with both links
//   dual_link duplicate <port_a> <port_b> <seconds>   one router session per link, each put twice
#include "tierlink/zenoh_link.hpp"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{

zenoh::Session open_edge(const std::vector<std::string> & ports)
{
  std::vector<std::string> connect;
  for (const std::string & p : ports) {
    connect.push_back("tcp/127.0.0.1:" + p + "?rel=1");
    connect.push_back("udp/127.0.0.1:" + p + "?rel=0");
  }
  auto c = tierlink::make_config("router", connect, {}, std::nullopt);
  c.insert_json5("transport/unicast/max_links", "8");
  return zenoh::Session::open(std::move(c));
}

zenoh::Publisher publisher(zenoh::Session & s, const char * key, bool reliable)
{
  auto o = zenoh::Session::PublisherOptions::create_default();
  o.reliability = reliable ? Z_RELIABILITY_RELIABLE : Z_RELIABILITY_BEST_EFFORT;
  o.congestion_control = Z_CONGESTION_CONTROL_DROP;
  return s.declare_publisher(zenoh::KeyExpr(key), std::move(o));
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 5) {
    std::fprintf(stderr, "usage: %s multilink|duplicate <port_a> <port_b> <seconds>\n", argv[0]);
    return 1;
  }
  const bool duplicate = std::string(argv[1]) == "duplicate";
  const int seconds = std::atoi(argv[4]);
  auto sc = tierlink::make_config(
    "router", {}, {"tcp/127.0.0.1:17447", "udp/127.0.0.1:17447"}, std::nullopt);
  sc.insert_json5("transport/unicast/max_links", "8");
  auto server = zenoh::Session::open(std::move(sc));
  std::mutex m;
  const auto t0 = std::chrono::steady_clock::now();
  const auto ms = [&] {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  };
  auto sub = server.declare_subscriber(
    zenoh::KeyExpr("exp/**"),
    [&](const zenoh::Sample & s) {
      const auto bytes = s.get_payload().as_vector();
      std::uint64_t seq = 0;
      std::memcpy(&seq, bytes.data(), sizeof(seq));
      const std::lock_guard<std::mutex> lock(m);
      std::printf(
        "rx %s %lu %.1f\n", std::string(s.get_keyexpr().as_string_view()).c_str(),
        static_cast<unsigned long>(seq), ms());
    },
    zenoh::closures::none);

  std::vector<zenoh::Session> edges;
  if (duplicate) {
    edges.push_back(open_edge({argv[2]}));
    edges.push_back(open_edge({argv[3]}));
  } else {
    edges.push_back(open_edge({argv[2], argv[3]}));
  }
  std::vector<zenoh::Publisher> pubs;
  for (zenoh::Session & e : edges) {
    pubs.push_back(publisher(e, "exp/be", false));
    pubs.push_back(publisher(e, "exp/rel", true));
  }
  std::this_thread::sleep_for(std::chrono::seconds(2));
  for (std::uint64_t seq = 0; seq < static_cast<std::uint64_t>(seconds) * 50; ++seq) {
    std::vector<std::uint8_t> p(100, 0);
    std::memcpy(p.data(), &seq, sizeof(seq));
    for (zenoh::Publisher & pub : pubs) {
      pub.put(zenoh::Bytes(p));
    }
    {
      const std::lock_guard<std::mutex> lock(m);
      std::printf("tx %lu %.1f\n", static_cast<unsigned long>(seq), ms());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::seconds(2));
  return 0;
}
