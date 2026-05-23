# PICO Camera Test APK

This guide describes the conservative side-by-side workflow for showing the
SONIC camera feed inside a PICO-native XRoboToolkit test APK without replacing
the known-good XRoboToolkit app.

## PC Camera Bridge

Start the normal camera server first, then run the bridge from the workstation:

```bash
source .venv_data_collection/bin/activate
python gear_sonic/scripts/run_pico_camera_bridge.py \
    --camera-host localhost \
    --camera-port 5555
```

For the real robot, point `--camera-host` at the robot camera server IP:

```bash
python gear_sonic/scripts/run_pico_camera_bridge.py \
    --camera-host 192.168.123.164 \
    --camera-port 5555
```

The bridge prints two URLs:

```text
http://<pc-ip>:8088/latest.jpg
http://<pc-ip>:8088/status.json
```

Use `latest.jpg` as the passive texture source in the PICO test APK. Use
`status.json` during setup to confirm the selected camera name, output size,
frame count, and frame age.

Useful options:

| Flag | Default | Description |
|---|---:|---|
| `--http-port` | `8088` | HTTP port exposed to the PICO headset |
| `--fps` | `20` | Target bridge encode rate |
| `--max-width` | `960` | Max output image width |
| `--jpeg-quality` | `70` | JPEG quality |
| `--camera-name` | `all` | Use one camera stream name, or `all` for tiled streams |

## Side-By-Side Test APK Requirements

The repository does not include the XRoboToolkit Unity Client source. Make the
following changes in a separate XRoboToolkit Unity Client checkout:

- Change Android package name to a test package, for example
  `com.xrrobotics.xrobotoolkit.camera_test`.
- Change the app label to `XRoboToolkit Camera Test`.
- Keep the original APK installed on PICO. Install the test APK alongside it;
  do not overwrite `XRoboToolkit-PICO-1.1.1.apk`.
- Keep the original PC Service, tracking, controller input, and body tracking
  send logic unchanged.
- Add only a passive camera preview panel that polls
  `http://<pc-ip>:8088/latest.jpg`.
- Disable raycast/collider/button handling on the preview panel. Do not bind
  trigger, grip, ABXY, joystick, or stick-click input to the panel.

## Unity Preview Implementation Notes

The repository includes a standalone Unity component at
`tools/pico_camera_test_apk/SonicCameraPreview.cs`. Copy that file into the
separate XRoboToolkit Unity Client checkout and attach it to a passive
`RawImage` panel.

The component follows this pattern:

```csharp
using System.Collections;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.UI;

public class SonicCameraPreview : MonoBehaviour
{
    public string latestJpegUrl = "http://192.168.1.10:8088/latest.jpg";
    public RawImage targetImage;
    public float refreshHz = 10.0f;

    private void OnEnable()
    {
        if (targetImage != null)
        {
            targetImage.raycastTarget = false;
        }
        StartCoroutine(RefreshLoop());
    }

    private IEnumerator RefreshLoop()
    {
        var wait = new WaitForSeconds(1.0f / Mathf.Max(1.0f, refreshHz));
        while (enabled)
        {
            using (var request = UnityWebRequestTexture.GetTexture(latestJpegUrl, false))
            {
                request.SetRequestHeader("Cache-Control", "no-cache");
                yield return request.SendWebRequest();

                if (request.result == UnityWebRequest.Result.Success)
                {
                    var downloaded = DownloadHandlerTexture.GetContent(request);
                    if (targetImage != null)
                    {
                        var previous = targetImage.texture;
                        targetImage.texture = downloaded;
                        if (previous != null)
                        {
                            Destroy(previous);
                        }
                    }
                }
            }
            yield return wait;
        }
    }
}
```

## Validation Checklist

Before using the test APK on a real robot:

- Confirm both apps are present on PICO: original XRoboToolkit and
  `XRoboToolkit Camera Test`.
- Open the original app and verify it still connects to PC Service.
- Open the test app and verify PC Service status is still `WORKING`.
- Run `python gear_sonic/scripts/pico_manager_thread_server.py --manager` and
  compare A/B/X/Y, trigger, grip, joystick, stick click, and body tracking
  against the original app.
- Verify trigger controls hand grasp and is not consumed by the preview panel.
- Test in simulation or a safe OFF state before any real robot teleoperation.
