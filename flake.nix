{
  description = "RBDyn provides a set of classes and functions to model the dynamics of rigid body systems.";

  inputs.mc-rtc-nix.url = "github:mc-rtc/nixpkgs";

  inputs.spacevecalg.url = "github:jrl-umi3218/SpaceVecAlg/pull/74/head";
  inputs.spacevecalg.inputs.mc-rtc-nix.follows = "mc-rtc-nix";

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkFlakoboros inputs (
      { lib, ... }:
      let
        cppStandards = [
          "17"
          "20"
        ];
        mkCppOverlay = std: _final: prev: {
          rbdyn = prev.rbdyn.overrideAttrs {
            cmakeFlags = prev.rbdyn.cmakeFlags ++ [ "-DCMAKE_CXX_STANDARD=${std}" ];
          };
        };
      in
      {
        extraPyPackages = [
          "rbdyn"
          "numpy"
          "nanoeigenpy"
          "nanobind"
          "pytest"
        ];

        overlays = [
          inputs.spacevecalg.overlays.flakoboros
        ];

        # overrides.rbdyn = {pkgs-final, ...}:
        # {
        #   spacevecalg = inputs.spacevecalg.packages.${pkgs-final.system}.spacevecalg;
        # };

        overrideAttrs.rbdyn =
          { pkgs-final, drv-prev, ... }:
          {
            pname = "rbdyn-nanobind";
            src = lib.cleanSource ./.;
            dontWrapQtApps = true; # fixme
            outputs = [
              "out"
              "doc"
            ];
            cmakeFlags = [
              (lib.cmakeBool "PYTHON_BINDINGS" false)
              (lib.cmakeBool "BUILD_DOCUMENTATION" true)
              (lib.cmakeBool "INSTALL_DOCUMENTATION" true)
              (lib.cmakeBool "NANOBIND_BINDINGS" true)
              (lib.cmakeBool "NANOBIND_DOCUMENTATION" true)
              (lib.cmakeBool "BENCHMARKS" true)
            ];
            nativeCheckInputs = with pkgs-final; [ python3Packages.pythonImportsCheckHook ];
            pythonImportsCheck = [ "rbdyn" ];
            pytestFlagsArray = [ "$src/binding/nanobind/tests" ];
            nativeBuildInputs =
              with pkgs-final;
              [
                python3Packages.python
                python3Packages.pythonImportsCheckHook
                python3Packages.pytestCheckHook
                doxygen
                graphviz
                jrl-cmakemodulesv2
                gbenchmark
                # nanobind documentation
                sphinx
                sphinx-cmake
                python3Packages.sphinx-autodoc2
                python3Packages.sphinx-book-theme
              ]
              ++ drv-prev.nativeBuildInputs;
            propagatedBuildInputs =
              with pkgs-final;
              [
                python3Packages.numpy
                python3Packages.nanoeigenpy
                python3Packages.nanobind
              ]
              ++ drv-prev.propagatedBuildInputs;
            # XXX: Without this fixupPhase fails due to RPATHS references to /build/
            preFixup = lib.optionalString (!pkgs-final.stdenv.hostPlatform.isDarwin) ''
              patchelf --shrink-rpath --allowed-rpath-prefixes "$NIX_STORE" $out/${pkgs-final.python3Packages.python.sitePackages}/rbdyn/_rbdyn.*.so
            '';
          };

        pyPackages = {
          rbdyn =
            {
              pkgs,
              toPythonModule,
            }:
            (toPythonModule (pkgs.rbdyn.override { }));
        };
        extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
      }
    );
}
