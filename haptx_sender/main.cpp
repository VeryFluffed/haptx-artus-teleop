// HaptX G1 glove -> haptx_artus_teleop.py sender.
//
// Reads finger motion capture from one HaptX glove, runs the HaptX natural-angle hand IK
// (the same solver the Unreal plugin uses in "Natural" animation mode), and streams the
// resulting joint angles as JSON lines to 127.0.0.1:<port>, where haptx_artus_teleop.py
// maps them onto the ARTUS Lite.
//
// Every message is one line of JSON, angles in degrees, flexion positive when curling:
//   {"index_spread": 3.1, "index_mcp": 42.0, "index_pip": 55.2, "index_dip": 30.0, ...,
//    "thumb_cmc_spread": 10.0, "thumb_cmc_flex": 20.0, "thumb_mcp": 15.0, "thumb_ip": 25.0}
// Fingers whose solve is invalid this frame are left out; the Python side keeps their last value.
//
// Usage:
//   haptx_sender.exe [--hand right|left] [--port 65433] [--rate 90] [--print]

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <HaptxApi/alternate_hand_ik.h>
#include <HaptxApi/anim_frame.h>
#include <HaptxApi/haptx_system.h>
#include <HaptxApi/logging.h>
#include <HaptxApi/mocap_frame.h>
#include <HaptxApi/mocap_system.h>
#include <HaptxApi/user_profile.h>
#include <HaptxApi/user_profile_database.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

using namespace HaptxApi;

namespace {

std::atomic<bool> g_running{true};

BOOL WINAPI onConsoleCtrl(DWORD) {
  g_running = false;
  return TRUE;
}

constexpr float RAD_TO_DEG = 57.29577951f;

// JSON key prefixes per HaptX finger, in the order of the HaptxApi::Finger enum.
// The thumb uses its own anatomical names (CMC / MCP / IP) instead of MCP / PIP / DIP.
const char* const FINGER_NAMES[F_LAST] = {"thumb", "index", "middle", "ring", "pinky"};

struct Args {
  RelativeDirection hand{RD_RIGHT};
  int port{65433};
  double rate_hz{90.0};
  bool print{false};
};

Args parseArgs(int argc, char** argv) {
  Args args;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--hand" && i + 1 < argc) {
      args.hand = std::string(argv[++i]) == "left" ? RD_LEFT : RD_RIGHT;
    } else if (a == "--port" && i + 1 < argc) {
      args.port = std::atoi(argv[++i]);
    } else if (a == "--rate" && i + 1 < argc) {
      args.rate_hz = std::atof(argv[++i]);
    } else if (a == "--print") {
      args.print = true;
    } else {
      printf("Usage: haptx_sender.exe [--hand right|left] [--port 65433] [--rate 90] [--print]\n");
      std::exit(a == "--help" || a == "-h" ? 0 : 1);
    }
  }
  return args;
}

// Blocks until connected to the teleop script (or Ctrl+C). Returns INVALID_SOCKET on Ctrl+C.
SOCKET connectToTeleop(int port) {
  bool warned = false;
  while (g_running) {
    SOCKET sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<u_short>(port));
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) {
      int one = 1;  // Small, frequent messages: don't let Nagle batch them.
      setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&one), sizeof(one));
      printf("Connected to haptx_artus_teleop.py on 127.0.0.1:%d.\n", port);
      return sock;
    }
    closesocket(sock);
    if (!warned) {
      printf("Waiting for haptx_artus_teleop.py to listen on 127.0.0.1:%d ...\n", port);
      warned = true;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  return INVALID_SOCKET;
}

UserProfile loadUserProfile() {
  if (auto username = UserProfileDatabase::getActiveUsername()) {
    if (auto profile = UserProfileDatabase::getUserProfile(*username)) {
      printf("Using the active profile from the HaptX User Profile Utility.\n");
      return *profile;
    }
  }
  printf("No active HaptX user profile; using the default (average) hand dimensions.\n");
  return UserProfile();
}

// Appends one finger's angles to the JSON object. Returns false if the solve was invalid.
bool appendFinger(std::ostringstream& json, Finger finger, const FingerAngleFrame& angles,
                  bool* first) {
  if (!angles.flexion.isValid() || !angles.adduction.isValid()) {
    return false;
  }
  // HaptX flexion is negative when curling; ARTUS flexion is positive when curling.
  const float j1 = -angles.flexion.theta_mcp_rad * RAD_TO_DEG;
  const float j2 = -angles.flexion.theta_pip_rad * RAD_TO_DEG;
  const float j3 = -angles.flexion.theta_dip_rad * RAD_TO_DEG;
  const float spread = angles.adduction.angle_rad * RAD_TO_DEG;

  const char* keys[4];
  std::string n = FINGER_NAMES[finger];
  std::string k_spread, k_j1, k_j2, k_j3;
  if (finger == F_THUMB) {
    k_spread = "thumb_cmc_spread";
    k_j1 = "thumb_cmc_flex";
    k_j2 = "thumb_mcp";
    k_j3 = "thumb_ip";
  } else {
    k_spread = n + "_spread";
    k_j1 = n + "_mcp";
    k_j2 = n + "_pip";
    k_j3 = n + "_dip";
  }
  keys[0] = k_spread.c_str();
  keys[1] = k_j1.c_str();
  keys[2] = k_j2.c_str();
  keys[3] = k_j3.c_str();
  const float values[4] = {spread, j1, j2, j3};
  for (int i = 0; i < 4; ++i) {
    json << (*first ? "" : ", ") << '"' << keys[i] << "\": " << values[i];
    *first = false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0);  // Show progress immediately, even when piped to a file.
  const Args args = parseArgs(argc, argv);
  SetConsoleCtrlHandler(onConsoleCtrl, TRUE);
  Logging::registerOutput("debug", std::make_shared<Logging::StdErrLogWriter>());

  const char* hand_name = args.hand == RD_LEFT ? "left" : "right";
  printf("\nHAPTX -> ARTUS SENDER (%s hand)\n===============================\n", hand_name);

  // Find the mocap system for the requested glove.
  HaptxSystem haptx_system;
  haptx_system.detectDevices(PluginType::NATIVE_SDK);
  std::shared_ptr<MocapSystem> mocap_system;
  for (const auto& ms : haptx_system.getMocapSystems()) {
    if (ms && ms->getGlove() && ms->getGlove()->handedness == args.hand) {
      mocap_system = ms;
      break;
    }
  }
  if (!mocap_system) {
    printf("No %s HaptX glove found. Is the Airpack on and the glove connected? "
           "Check the HaptX Dashboard.\n", hand_name);
    return 1;
  }
  if (auto ret = mocap_system->init(); !ret) {
    printf("MocapSystem::init() failed with error code %d: %s.\n", static_cast<int>(ret.error()),
           toString(ret.error()).c_str());
    return 1;
  }
  std::shared_ptr<Glove> glove = mocap_system->getGlove();
  if (glove->is_simulated) {
    printf("WARNING: the %s glove is SIMULATED (no real hardware detected). "
           "No real finger data will be sent.\n", hand_name);
  }
  printf("Glove: %s (serial %s)\n", glove->casual_name.c_str(),
         mocap_system->getSerialNumberAsString().c_str());

  const UserProfile profile = loadUserProfile();
  AlternateHandIk::Config ik_config;  // HaptX defaults, same as the Unreal plugin's natural mode.

  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    printf("WSAStartup failed.\n");
    return 1;
  }
  SOCKET sock = connectToTeleop(args.port);

  const auto period = std::chrono::duration<double>(1.0 / args.rate_hz);
  auto next_tick = std::chrono::steady_clock::now();
  auto last_print = next_tick;
  std::unordered_map<Finger, FingerAngleHint> hints;  // Solver history, carried between frames.
  int invalid_streak = 0;
  // Why frames were dropped in the last second; reported if nothing was sent in that second.
  std::map<std::string, int> drops;
  int sent_this_second = 0;
  auto last_report = std::chrono::steady_clock::now();

  while (g_running && sock != INVALID_SOCKET) {
    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next_tick);

    if (const auto now = std::chrono::steady_clock::now(); now - last_report > std::chrono::seconds(1)) {
      if (sent_this_second == 0 && !drops.empty()) {
        printf("No frames sent in the last second. Dropped:");
        for (const auto& d : drops) printf(" %s x%d;", d.first.c_str(), d.second);
        printf("\n");
      }
      drops.clear();
      sent_this_second = 0;
      last_report = now;
    }

    auto update_ret = mocap_system->update();
    if (!update_ret) {
      // MOCAP_SOLVER_ERROR and MOCAP_BAD_SENSOR_DATA are benign and transient (see HaptX's
      // CppStarterProject); anything else means the frame is unusable.
      const ReturnCode err = update_ret.error();
      if (err != ReturnCode::MOCAP_SOLVER_ERROR && err != ReturnCode::MOCAP_BAD_SENSOR_DATA) {
        if (err == ReturnCode::LOST_CONNECTION) {
          printf("Lost connection to the glove.\n");
          break;
        }
        ++drops["update() " + toString(err)];
        continue;
      }
    }

    MocapFrame mocap_frame;
    if (auto ret = mocap_system->addToMocapFrame(&mocap_frame); !ret) {
      ++drops["addToMocapFrame() " + toString(ret.error())];
      continue;
    }
    mocap_frame.hints = hints;
    AnimFrame anim_frame;
    if (!AlternateHandIk::addToAnimFrame(glove, ik_config, mocap_frame, profile, &anim_frame)) {
      ++drops["hand IK (" + std::to_string(mocap_frame.transforms.size()) + " mocap transforms)"];
      if (++invalid_streak == static_cast<int>(args.rate_hz)) {
        printf("Hand IK has failed for 1 s. Check glove fit and the HaptX Dashboard.\n");
      }
      continue;
    }
    invalid_streak = 0;
    hints = anim_frame.hints;

    std::ostringstream json;
    json.setf(std::ios::fixed);
    json.precision(2);
    json << '{';
    bool first = true;
    for (int f = 0; f < F_LAST; ++f) {
      auto it = anim_frame.angles.find(static_cast<Finger>(f));
      if (it != anim_frame.angles.end()) {
        appendFinger(json, static_cast<Finger>(f), it->second, &first);
      }
    }
    // The natural-angle solver doesn't report the thumb, so also send its raw joint rotations
    // (Euler x/y/z in degrees, joint 1 relative to HaptX's resting thumb orientation). The
    // Python side picks the axes that track thumb flexion and spread.
    if (anim_frame.angles.find(F_THUMB) == anim_frame.angles.end()) {
      for (int fj = 0; fj < FJ_LAST; ++fj) {
        auto it = anim_frame.l_orientations.find(
            getBodyPartJoint(glove->handedness, F_THUMB, static_cast<FingerJoint>(fj)));
        if (it == anim_frame.l_orientations.end()) {
          continue;
        }
        Quaternion q = it->second;
        if (fj == FJ_JOINT1) {
          q = JOINT1_ORIENT_CONVENTIONS[glove->handedness][F_THUMB].getInverse() * q;
        }
        const Vector3D e = q.toEuler();
        const char axes[3] = {'x', 'y', 'z'};
        for (int a = 0; a < 3; ++a) {
          json << (first ? "" : ", ") << "\"thumb_j" << (fj + 1) << '_' << axes[a]
               << "\": " << e[a] * RAD_TO_DEG;
          first = false;
        }
      }
    }
    json << "}\n";
    if (first) {
      ++drops["no valid fingers (" + std::to_string(anim_frame.angles.size()) + " solved)"];
      continue;
    }

    const std::string line = json.str();
    if (send(sock, line.c_str(), static_cast<int>(line.size()), 0) == SOCKET_ERROR) {
      printf("haptx_artus_teleop.py disconnected.\n");
      closesocket(sock);
      sock = connectToTeleop(args.port);
      continue;
    }
    ++sent_this_second;

    const auto now = std::chrono::steady_clock::now();
    if (args.print && now - last_print > std::chrono::milliseconds(250)) {
      last_print = now;
      printf("%s", line.c_str());
    }
  }

  if (sock != INVALID_SOCKET) {
    closesocket(sock);
  }
  WSACleanup();
  printf("Sender stopped.\n");
  return 0;
}
