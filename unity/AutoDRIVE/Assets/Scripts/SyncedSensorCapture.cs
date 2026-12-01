using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using TMPro;
using UnityEngine;

public class WebSocketChatClient : MonoBehaviour
{
    [Header("WebSocket")]
    public string serverUrl = "ws://localhost:8765";

    [Header("UI")]
    public TMP_InputField inputField;
    public TMP_Text chatLog;

    private ClientWebSocket socket;
    private CancellationTokenSource cancellationTokenSource;

    private readonly ConcurrentQueue<string> receivedMessages
        = new ConcurrentQueue<string>();


    private async void Start()
    {
        await ConnectToServer();
    }


    private async Task ConnectToServer()
    {
        socket = new ClientWebSocket();
        cancellationTokenSource = new CancellationTokenSource();

        try
        {
            receivedMessages.Enqueue(
                $"[Unity] Connecting to {serverUrl}..."
            );

            await socket.ConnectAsync(
                new Uri(serverUrl),
                cancellationTokenSource.Token
            );

            receivedMessages.Enqueue(
                "[Unity] Connected to Ubuntu."
            );

            _ = ReceiveLoop();
        }
        catch (Exception e)
        {
            receivedMessages.Enqueue(
                "[ERROR] " + e.Message
            );
        }
    }


    private async Task ReceiveLoop()
    {
        byte[] buffer = new byte[4096];

        try
        {
            while (
                socket != null &&
                socket.State == WebSocketState.Open
            )
            {
                using (MemoryStream memoryStream = new MemoryStream())
                {
                    WebSocketReceiveResult result;

                    do
                    {
                        result = await socket.ReceiveAsync(
                            new ArraySegment<byte>(buffer),
                            cancellationTokenSource.Token
                        );

                        if (
                            result.MessageType ==
                            WebSocketMessageType.Close
                        )
                        {
                            await socket.CloseAsync(
                                WebSocketCloseStatus.NormalClosure,
                                "Closing",
                                cancellationTokenSource.Token
                            );

                            receivedMessages.Enqueue(
                                "[Unity] Server disconnected."
                            );

                            return;
                        }

                        memoryStream.Write(
                            buffer,
                            0,
                            result.Count
                        );

                    } while (!result.EndOfMessage);


                    if (
                        result.MessageType ==
                        WebSocketMessageType.Text
                    )
                    {
                        string message =
                            Encoding.UTF8.GetString(
                                memoryStream.ToArray()
                            );

                        receivedMessages.Enqueue(
                            "[Ubuntu] " + message
                        );
                    }
                }
            }
        }
        catch (Exception e)
        {
            receivedMessages.Enqueue(
                "[ERROR] Receive: " + e.Message
            );
        }
    }


    public async void SendFromUnity()
    {
        if (
            socket == null ||
            socket.State != WebSocketState.Open
        )
        {
            AddChatMessage(
                "[Unity] WebSocket is not connected."
            );

            return;
        }

        string message = inputField.text;

        if (string.IsNullOrWhiteSpace(message))
            return;


        byte[] data = Encoding.UTF8.GetBytes(message);

        try
        {
            await socket.SendAsync(
                new ArraySegment<byte>(data),
                WebSocketMessageType.Text,
                true,
                cancellationTokenSource.Token
            );

            AddChatMessage(
                "[Unity] " + message
            );

            inputField.text = "";
            inputField.ActivateInputField();
        }
        catch (Exception e)
        {
            AddChatMessage(
                "[ERROR] Send: " + e.Message
            );
        }
    }


    private void Update()
    {
        while (
            receivedMessages.TryDequeue(
                out string message
            )
        )
        {
            AddChatMessage(message);
        }
    }


    private void AddChatMessage(string message)
    {
        if (chatLog == null)
            return;

        chatLog.text += message + "\n";
    }


    private async void OnDestroy()
    {
        if (
            socket != null &&
            socket.State == WebSocketState.Open
        )
        {
            try
            {
                await socket.CloseAsync(
                    WebSocketCloseStatus.NormalClosure,
                    "Unity closing",
                    CancellationToken.None
                );
            }
            catch
            {
            }
        }

        cancellationTokenSource?.Cancel();
        cancellationTokenSource?.Dispose();
        socket?.Dispose();
    }
}