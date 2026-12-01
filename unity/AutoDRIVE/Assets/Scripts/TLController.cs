using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class TLController : MonoBehaviour
{
    /*
    This script controls traffic light.
    */

    public Renderer Red;
    public Renderer Yellow;
    public Renderer Green;

    public Light RedLight;
    public Light YellowLight;
    public Light GreenLight;

    public Material RedLightOFF;
    public Material RedLightON;
    public Material YellowLightOFF;
    public Material YellowLightON;
    public Material GreenLightOFF;
    public Material GreenLightON;

    public int TLState = 0; // 0 = Red, 1 = Yellow, 2 = Green

    public int CurrentState
    {
        get { return TLState; }
        set { TLState = value; }
    }

    void Update()
    {
        // 1 = Red, 2 = Yellow, 3 = Green, anything else = all off
        SetLamp(Red,    RedLight,    TLState == 1, RedLightON,    RedLightOFF);
        SetLamp(Yellow, YellowLight, TLState == 2, YellowLightON, YellowLightOFF);
        SetLamp(Green,  GreenLight,  TLState == 3, GreenLightON,  GreenLightOFF);
    }

    // Null-safe: a lamp left unassigned (e.g. a removed Yellow lamp) is skipped
    // instead of throwing and aborting the rest of Update().
    private static void SetLamp(Renderer lamp, Light lampLight, bool on, Material onMat, Material offMat)
    {
        if (lamp != null)
        {
            Material mat = on ? onMat : offMat;
            if (mat != null) lamp.material = mat;
        }
        if (lampLight != null) lampLight.enabled = on;
    }
}
