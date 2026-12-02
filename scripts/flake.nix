{
  description = "Automated Python Development Environment";

  inputs = {
    nixpkgs.url = "github:nixos/nixpkgs/nixos-26.05";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = {
    self,
    nixpkgs,
    flake-utils,
  }:
    flake-utils.lib.eachDefaultSystem (system: let
      pkgs = import nixpkgs {
        inherit system;
        config.allowUnfree = true;
      };

      py = pkgs.python314Packages;

      # littlefs-python is not in nixpkgs: build it from PyPI
      littlefs-python = py.buildPythonPackage rec {
        pname = "littlefs-python";
        version = "0.19.0";
        pyproject = true;
        src = py.fetchPypi {
          pname = "littlefs_python";
          inherit version;
          hash = "sha256-TOjG7usnA6uvjLYPLatiSxevQrE989vGxC1BQrrXmlk=";
        };
        build-system = with py; [setuptools wheel cython setuptools-scm];
        env.SETUPTOOLS_SCM_PRETEND_VERSION = version;
        doCheck = false;
        pythonImportsCheck = ["littlefs"];
      };

      systemPackages = with pkgs; [
        python314

        # Core Runtimes
        uv
        git
        coreutils

        # Network & Archive Utilities
        curl
        unzip
        zip

        # Native Build Tools
        openssl
        stdenv.cc.cc
        cmake
        pkg-config

        # Extra CLI Tools
        tree
        htop
      ];

      pythonPackages = with py; [
        pip
        requests
        dbus-python

        numpy
        matplotlib
        pyserial
        littlefs-python
      ];

      runtimeLibs = with pkgs; [
        stdenv.cc.cc.lib
        glib
        zlib
        libGL
        libx11
        libxext
        libxrender
        libxinerama
        libxi
        libxcursor
      ];
    in {
      devShells.default = pkgs.mkShell {
        packages = systemPackages ++ pythonPackages ++ runtimeLibs;

        shellHook = "
          echo \"Declarative Python Workspace Active!\"
          echo \"Using python $(python3 --version) and uv $(uv --version)\"

          # Guarantee coreutils and system packages remain accessible in PATH
          export PATH=\"${pkgs.coreutils}/bin:$PATH\"

          # Links binary libraries dynamically
          export LD_LIBRARY_PATH=\"${pkgs.stdenv.cc.cc.lib}/lib:$LD_LIBRARY_PATH\"
        ";
      };
    });
}
