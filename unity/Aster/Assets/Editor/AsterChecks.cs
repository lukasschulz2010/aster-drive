using System;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEditor.Build.Reporting;
using UnityEngine;
using Aster;

public static class AsterChecks {
    const string ScenePath="Assets/Scenes/AsterCity.unity";
    [MenuItem("Aster/Open city")]
    public static void Open() {
        if(!EditorApplication.isPlaying && EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
            EditorSceneManager.OpenScene(ScenePath);
    }
    public static void Play() {
        EditorApplication.delayCall+=()=>{
            if(EditorApplication.isPlayingOrWillChangePlaymode)return;
            if(!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())return;
            EditorSceneManager.OpenScene(ScenePath);
            EditorApplication.isPlaying=true;
        };
    }
    [MenuItem("Aster/Build macOS player")]
    public static void Build() {
        var result=BuildPipeline.BuildPlayer(new[]{ScenePath},"Build/Aster.app",BuildTarget.StandaloneOSX,BuildOptions.None);
        if(result.summary.result!=BuildResult.Succeeded) throw new Exception("Player build failed");
    }
    // Batch-mode only. Never replace or save a currently edited scene.
    public static void Smoke() {
        if(!Application.isBatchMode)throw new Exception("Use Check-Aster.command with the Editor closed.");
        EditorSceneManager.OpenScene(ScenePath);
        var mode=Physics.simulationMode;
        try {
            Physics.simulationMode=SimulationMode.Script;
            var car=UnityEngine.Object.FindAnyObjectByType<AsterDrive>();
            if(car==null)throw new Exception("Missing AsterDrive");
            car.Start();Physics.SyncTransforms();
            bool route=Array.IndexOf(Environment.GetCommandLineArgs(),"--full-route")>=0;
            int steps=route?27500:400;
            for(int i=0;i<steps && car.EndReason==null;i++) {
                car.Advance();Physics.Simulate(AsterDrive.Dt);
                if(i%250==0)Debug.Log($"Aster step {i}, route {car.Progress:F1}, speed {car.Speed:F2}, lateral {car.Lateral:F2}");
                if(!float.IsFinite(car.Progress+car.Speed+car.Lateral+car.Steer+car.Acceleration))throw new Exception("Non-finite drive state");
            }
            Debug.Log($"Aster distance {car.Progress-10:F2} m, neural calls {car.NeuralTicks}, status {car.EndReason??"driving"}");
            if(car.mode!=AsterDrive.Driver.Route || car.NeuralTicks<70 || car.Progress<20 || (route?car.EndReason!="Arrived":car.EndReason!=null))
                throw new Exception("Unity drive check failed. Inspect route progress and incident in the log.");
            Debug.Log(route?"ASTER ROUTE PASS":"ASTER SMOKE PASS");
        }finally{Physics.simulationMode=mode;}
    }
}
