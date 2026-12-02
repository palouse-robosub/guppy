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
          packages = [
            # non ros
            
            # build
            pkgs.colcon
            pkgs.cmake
            pkgs.clang-tools
            pkgs.protobuf
            
            # deps
            pkgs.proxsuite
            pkgs.nlohmann_json

            (pkgs.python3.withPackages (ps: with ps; [
              pygame
              pip
              pyside6
              evdev
              supervision
              ultralytics
            ]))

            # extra
            pkgs.fastfetch
            pkgs.can-utils
            
            (with pkgs.rosPackages.jazzy; buildEnv {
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

                xacro
      
                # rqt
                rqt
                rqt-common-plugins
                
                # build
                ament-cmake
                ament-cmake-core # vectornav_msgs
                ament-cmake-python
                ament-lint-auto
                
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
              ];
            })
          ];
          shellHook = ''
            export LD_LIBRARY_PATH="${pkgs.libglvnd}/lib:${pkgs.mesa}/lib:$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '^/run/opengl-driver' | paste -sd:)"
            export __GLX_VENDOR_LIBRARY_NAME=mesa
            export __EGL_VENDOR_LIBRARY_FILENAMES="${pkgs.mesa}/share/glvnd/egl_vendor.d/50_mesa.json"
          '';
        };
      });
  nixConfig = {
    extra-substituters = [ "https://ros.cachix.org" "https://palouse-robosub.cachix.org" ];
    extra-trusted-public-keys = [ "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo=" "palouse-robosub.cachix.org-1:MWSQkQL5OBoYdznJhksTNkDYPm1hUUyr61LyvQeMkGE=" ];
  };
}
