{
  description = "Nix development environment for STM32F405 9-IMU Array Rust Firmware";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    fenix.url = "github:nix-community/fenix";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, fenix, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        targetToolchain = fenix.packages.${system}.combine [
          fenix.packages.${system}.latest.toolchain
          fenix.packages.${system}.targets.thumbv7em-none-eabihf.latest.rust-std
        ];
        pythonEnv = pkgs.python3.withPackages (ps: [ ps.numpy ps.pytest ]);
      in {
        devShells.default = pkgs.mkShell {
          buildInputs = [
            targetToolchain
            pythonEnv
            pkgs.probe-rs-tools
            pkgs.stlink
            pkgs.openocd
            pkgs.flip-link
            pkgs.pkg-config
            pkgs.libusb1
          ];

          shellHook = ''
            echo "STM32F405 9-IMU Array Rust Development Shell Loaded!"
            echo "Target: thumbv7em-none-eabihf"
          '';
        };
      });
}
