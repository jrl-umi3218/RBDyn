{
  description = "RBDyn provides a set of classes and functions to model the dynamics of rigid body systems.";

  inputs.mc-rtc-nix.url = "github:mc-rtc/nixpkgs";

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
        overrideAttrs.rbdyn =
          { pkgs-final, drv-prev, ... }:
          {
            src = lib.cleanSource ./.;
            nativeBuildInputs = drv-prev.nativeBuildInputs ++ [
              pkgs-final.jrl-cmakemodules
              pkgs-final.gbenchmark
            ];
            cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
              (lib.cmakeBool "BENCHMARKS" true)
            ];
          };
        pyOverrideAttrs.rbdyn = { };
        extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
      }
    );
}
