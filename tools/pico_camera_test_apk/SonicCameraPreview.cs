using System.Collections;
using UnityEngine;
using UnityEngine.Networking;
using UnityEngine.UI;

// Passive SONIC camera preview for a side-by-side XRoboToolkit PICO test APK.
// Attach this to a GameObject, assign targetImage, and set latestJpegUrl to:
//   http://<pc-wifi-ip>:8088/latest.jpg
public class SonicCameraPreview : MonoBehaviour
{
    public string latestJpegUrl = "http://192.168.1.10:8088/latest.jpg";
    public RawImage targetImage;
    public float refreshHz = 10.0f;

    private Coroutine refreshCoroutine;
    private Texture ownedTexture;

    private void OnEnable()
    {
        if (targetImage != null)
        {
            targetImage.raycastTarget = false;
        }
        refreshCoroutine = StartCoroutine(RefreshLoop());
    }

    private void OnDisable()
    {
        if (refreshCoroutine != null)
        {
            StopCoroutine(refreshCoroutine);
            refreshCoroutine = null;
        }

        if (ownedTexture != null)
        {
            Destroy(ownedTexture);
            ownedTexture = null;
        }
    }

    private IEnumerator RefreshLoop()
    {
        WaitForSeconds wait = new WaitForSeconds(1.0f / Mathf.Max(1.0f, refreshHz));

        while (enabled)
        {
            string url = latestJpegUrl + "?t=" + Time.frameCount;
            using (UnityWebRequest request = UnityWebRequestTexture.GetTexture(url, false))
            {
                request.SetRequestHeader("Cache-Control", "no-cache");
                yield return request.SendWebRequest();

                if (request.result == UnityWebRequest.Result.Success && targetImage != null)
                {
                    Texture downloaded = DownloadHandlerTexture.GetContent(request);
                    Texture previous = ownedTexture;
                    ownedTexture = downloaded;
                    targetImage.texture = ownedTexture;

                    if (previous != null)
                    {
                        Destroy(previous);
                    }
                }
            }

            yield return wait;
        }
    }
}
