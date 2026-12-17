// SPDX-License-Identifier: Apache-2.0
//
// kestrel_map_view — shows a saved map in Foxglove, without a camera, a bag or ROS.
//
//   kestrel_map_view <map.yml.gz> [options]
//
// Options:
//   --mcap FILE.mcap   write the map to this MCAP file (default: <map>.mcap next to the map);
//                      open it in Foxglove (Open local file) with
//                      tools/foxglove/kestrel_map_layout.json
//   --serve            also serve it on ws://0.0.0.0:PORT until Ctrl-C (Foxglove → Open connection)
//   --port P           WebSocket port for --serve (default 8765)
//   --config FILE      the configuration the map was made with (camera extrinsics place the points;
//                      voxel size and persistence lifetime); default: built-in defaults
//
// Shows: each session's keyframe path in its own colour with the loop closures between them
// (/map/sessions), the map points coloured by persistence (/map/points), and, if
// <map>.voxels.ot exists, the voxel map and its 2-D occupancy grid (/map/voxels, /map/grid).
// docs/visualization.md, "A saved map".

#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

#include "kestrel/common/logging.hpp"
#include "kestrel/config.hpp"
#include "kestrel/map/keyframe_map.hpp"
#include "kestrel/viz/map_view.hpp"

namespace {

std::atomic<bool> g_stop{false};

void usage() {
  std::cerr << "usage: kestrel_map_view <map.yml.gz> [--mcap FILE] [--serve] [--port P] "
               "[--config FILE]\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    usage();
    return 2;
  }
  const std::string map_path = argv[1];
  std::string mcap_path = map_path + ".mcap", config_path;
  bool serve = false;
  int port = 8765;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    const auto value = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
      return argv[++i];
    };
    try {
      if (a == "--mcap") {
        mcap_path = value();
      } else if (a == "--serve") {
        serve = true;
      } else if (a == "--port") {
        port = std::stoi(value());
      } else if (a == "--config") {
        config_path = value();
      } else {
        usage();
        return 2;
      }
    } catch (const std::exception& e) {
      KLOG_ERROR(e.what());
      return 2;
    }
  }

  try {
    const kestrel::Config config =
        config_path.empty() ? kestrel::Config{} : kestrel::loadConfig(config_path);
    const kestrel::KeyframeMap map = kestrel::loadKeyframeMap(map_path);
    const kestrel::StereoRig rig(config.camera);
    const kestrel::SavedMapView view(map, rig, config.mapping, map_path + ".voxels.ot");
    const auto& s = view.summary();
    KLOG_INFO(map_path << ": " << s.sessions << " session(s), " << s.keyframes << " keyframes, "
                       << s.loop_edges << " loop edges, " << s.points << " points, "
                       << (s.voxels >= 0 ? std::to_string(s.voxels) + " occupied voxels"
                                         : std::string("no voxel map")));
    {
      std::filesystem::remove(mcap_path);  // the SDK does not overwrite
      kestrel::FoxgloveOptions options;
      options.mcap_path = mcap_path;
      kestrel::FoxgloveVisualizer viz(options, rig);
      view.log(viz);
    }  // the MCAP file is complete here
    KLOG_INFO("wrote " << mcap_path);
    if (serve) {
      std::signal(SIGINT, [](int) { g_stop = true; });
      std::signal(SIGTERM, [](int) { g_stop = true; });
      kestrel::FoxgloveOptions options;
      options.websocket = true;
      options.port = static_cast<uint16_t>(port);
      kestrel::FoxgloveVisualizer viz(options, rig);
      KLOG_INFO("serving on ws://0.0.0.0:" << port << " (Ctrl-C to stop)");
      // A client that connects later has missed the messages: send the map again every 2 s.
      while (!g_stop) {
        view.log(viz);
        for (int i = 0; i < 20 && !g_stop; ++i) {
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      }
    }
  } catch (const std::exception& e) {
    KLOG_ERROR(e.what());
    return 1;
  }
  return 0;
}
