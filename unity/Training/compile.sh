#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
root="${UNITY_SCRIPTS:-/Applications/Unity/Hub/Editor/6000.6.9f1/Unity.app/Contents/Resources/Scripting}"
mono="$root/MonoBleedingEdge/bin/mono"
csc="$root/MonoBleedingEdge/lib/mono/4.5/csc.exe"
out=build-dev/unity-compile
mkdir -p "$out"
"$mono" "$csc" -nologo -optimize+ -out:"$out"/Verify.exe unity/Aster/Assets/Scripts/DrivePolicy.cs unity/Training/Verify.cs
node unity/Training/vectors.cjs
"$mono" "$out/Verify.exe"
ML_ASSEMBLIES="${ML_ASSEMBLIES:-$PWD/unity/Aster/Library/ScriptAssemblies}"
if [ -f "$ML_ASSEMBLIES/Unity.ML-Agents.dll" ];then
 refs=()
 for x in CoreModule PhysicsModule VehiclesModule InputLegacyModule TextRenderingModule IMGUIModule JSONSerializeModule AudioModule ImageConversionModule;do
   refs+=("-r:$root/Managed/UnityEngine/UnityEngine.$x.dll")
 done
 for x in Unity.ML-Agents Unity.InferenceEngine Unity.Collections Unity.Mathematics;do
   refs+=("-r:$ML_ASSEMBLIES/$x.dll")
 done
 "$mono" "$csc" -nologo -optimize+ -target:library -out:"$out/Aster.dll" -r:"$root/MonoBleedingEdge/lib/mono/4.5/Facades/netstandard.dll" "${refs[@]}" unity/Aster/Assets/Scripts/*.cs
 "$mono" "$csc" -nologo -target:library -out:"$out/AsterEditor.dll" -r:"$out/Aster.dll" -r:"$root/Managed/UnityEngine/UnityEditor.CoreModule.dll" -r:"$root/MonoBleedingEdge/lib/mono/4.5/Facades/netstandard.dll" "${refs[@]}" unity/Aster/Assets/Editor/*.cs
 echo "PASS runtime and Editor C# compilation with Unity and ML-Agents assemblies"
else
 echo "Skipped full C# compilation. Set ML_ASSEMBLIES to an imported project's Library/ScriptAssemblies folder."
fi
"$mono" "$csc" -nologo -optimize+ -out:"$out/RouteCheck.exe" -r:"$root/Managed/UnityEngine/UnityEngine.CoreModule.dll" -r:"$root/MonoBleedingEdge/lib/mono/4.5/Facades/netstandard.dll" -r:System.Web.Extensions.dll unity/Aster/Assets/Scripts/{DrivePolicy,Metro}.cs unity/Training/RouteCheck.cs
MONO_PATH="$root/Managed/UnityEngine" "$mono" "$out/RouteCheck.exe"
