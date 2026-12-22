#!/bin/sh
# Usage: build.sh <KSP_x64_Data/Managed folder>. Needs Mono's mcs.
set -e
M="$1"; cd "$(dirname "$0")"; mkdir -p GameData/KRF/Plugins
mcs -target:library -optimize -nostdlib -noconfig -langversion:6 -out:GameData/KRF/Plugins/KRF.dll \
  -r:"$M/mscorlib.dll" -r:"$M/System.dll" -r:"$M/System.Core.dll" -r:"$M/Assembly-CSharp.dll" \
  -r:"$M/UnityEngine.dll" -r:"$M/UnityEngine.CoreModule.dll" -r:"$M/UnityEngine.PhysicsModule.dll" \
  -r:"$M/UnityEngine.IMGUIModule.dll" -r:"$M/UnityEngine.UI.dll" -r:"$M/UnityEngine.InputLegacyModule.dll" Source/*.cs
