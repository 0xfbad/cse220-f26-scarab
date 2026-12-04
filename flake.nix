{
  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-24.05";

  outputs =
    { nixpkgs, ... }:
    let
      pkgs = nixpkgs.legacyPackages.x86_64-linux;
    in
    {
      # gcc 13 breaks the build
      devShells.x86_64-linux.default = pkgs.mkShell.override { stdenv = pkgs.gcc11Stdenv; } {
        packages = [
          pkgs.cmake
          pkgs.git
          pkgs.gnumake
          pkgs.perl
          pkgs.python3
        ];

        buildInputs = [
          pkgs.boost
          pkgs.libconfig
          pkgs.snappy
          pkgs.zlib
        ];

        # the build fails without it
        SCARAB_ENABLE_PT_MEMTRACE = "1";
      };
    };
}
