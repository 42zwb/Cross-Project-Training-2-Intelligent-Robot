// Use the same WorldControl request as ign service without loading the CLI.
// The external observer starts its clock before launching this process.
#include <iostream>
#include <string_view>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/world_control.pb.h>
#include <ignition/transport/Node.hh>

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  const std::string_view action(argv[1]);
  if (action != "pause" && action != "resume") return 2;
  ignition::transport::Node node;
  ignition::msgs::WorldControl request;
  ignition::msgs::Boolean response;
  request.set_pause(action == "pause");
  bool accepted = false;
  if (!node.Request("/world/fleet_arena/control", request, 1500, response, accepted)
      || !accepted || !response.data()) {
    std::cerr << "WorldControl did not acknowledge " << action << '\n';
    return 1;
  }
  return 0;
}
