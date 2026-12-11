{
  inputs = {
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    nixpkgs.follows = "nix-ros-overlay/nixpkgs";  # IMPORTANT!!!
  };
  outputs = { self, nix-ros-overlay, nixpkgs }:
    nix-ros-overlay.inputs.flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ nix-ros-overlay.overlays.default ];
        };
      in {
        devShells.default = pkgs.mkShell {
          name = "guppy_ros";
          packages = with pkgs; [
            # non ros

            # build
            colcon
            cmake
            clang-tools

            # deps
            proxsuite
            nlohmann_json
            #tinyxml-2

            (python3.withPackages (ps: with ps; [
              pygame
              pip
              pyside6
              evdev
              supervision
              ultralytics
            ]))

            # extra
            fastfetch
            can-utils

            # development
            basedpyright
            ruff

            (with rosPackages.jazzy; buildEnv {
              # ros packages
              paths = [
                # ros base
                ros-core
                ros-base
                rclcpp
                rclpy

                # ros msgs
                std-msgs
                geometry-msgs
                sensor-msgs
                nav-msgs

                # rqt
                rqt
                rqt-common-plugins

                # build
                ament-cmake
                ament-cmake-core # vectornav_msgs
                ament-cmake-python
                ament-lint-auto

                # testing
                ament-cmake-gtest
                gtest-vendor

                # launch
                launch
                launch-ros
                launch-xml

                # rviz
                rviz2

                # vision
                image-transport
                compressed-image-transport

                # foxglove
                foxglove-bridge

                # bagging
                rosbag2
                rosbag2-compression
                rosbag2-py
                
                # deps
                ros2-control
                control-toolbox
                ros-gz-interfaces # gncea_autonomy
                python-cmake-module # vecornav_msgs
                marine-acoustic-msgs # waterlinked_dvl_driver
                ros-gz-sim # gncea_description
                ros-gz-bridge # sim
                joint-state-publisher # sim
                odom-to-tf-ros2
              ];
            })
          ];
          # shellHook = ''
          #   fastfetch -l ./.github/guppy.txt
          # '';
        };
      });
  nixConfig = {
    extra-substituters = [ "https://ros.cachix.org" "https://palouse-robosub.cachix.org" ];
    extra-trusted-public-keys = [ "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo=" "palouse-robosub.cachix.org-1:MWSQkQL5OBoYdznJhksTNkDYPm1hUUyr61LyvQeMkGE=" ];
  };
}
