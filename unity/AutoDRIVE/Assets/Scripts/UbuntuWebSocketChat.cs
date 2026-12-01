using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using TMPro;
using UnityEngine;

public class UbuntuWebSocketChat : MonoBehaviour
{
    [Header("WebSocket")]
    public string serverUrl = "ws://localhost:8765";

    [Header("UI")]
    public TMP_InputField inputField;
    public TMP_Text chatLog;

    private ClientWebSocket socket;
    private CancellationTokenSource cancellationTokenSource;

    // WebSocket에서 받은 메시지를 임시 저장
    // Unity UI는 Update()에서 처리
    private readonly ConcurrentQueue<string> receivedMessages =
        new ConcurrentQueue<string>();


    private async void Start()
    {
        await ConnectToUbuntu();
    }


    private async Task ConnectToUbuntu()
    {
        socket = new ClientWebSocket();
        cancellationTokenSource = new CancellationTokenSource();

        AddChatMessage(
            "[Unity] Connecting to " + serverUrl
        );

        try
        {
            await socket.ConnectAsync(
                new Uri(serverUrl),
                cancellationTokenSource.Token
            );

            AddChatMessage(
                "[Unity] Connected to Ubuntu."
            );

            // Ubuntu에서 오는 메시지 계속 수신
            _ = ReceiveLoop();
        }
        catch (Exception e)
        {
            AddChatMessage(
                "[ERROR] Connection failed: " + e.Message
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

                        // Ubuntu 서버가 연결 종료
                        if (
                            result.MessageType ==
                            WebSocketMessageType.Close
                        )
                        {
                            receivedMessages.Enqueue(
                                "[Unity] Ubuntu disconnected."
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
        catch (OperationCanceledException)
        {
            // Unity 종료 시 정상적으로 발생 가능
        }
        catch (Exception e)
        {
            receivedMessages.Enqueue(
                "[ERROR] Receive failed: " + e.Message
            );
        }
    }


    // Unity Button에 연결할 함수
    public void SendMessageToUbuntu()
    {
        _ = SendMessageToUbuntuAsync();
    }


    private async Task SendMessageToUbuntuAsync()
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

        if (inputField == null)
        {
            AddChatMessage(
                "[ERROR] InputField is not assigned."
            );

            return;
        }

        string message = inputField.text;

        if (string.IsNullOrWhiteSpace(message))
        {
            return;
        }

        byte[] data =
            Encoding.UTF8.GetBytes(message);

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
                "[ERROR] Send failed: " + e.Message
            );
        }
    }


    private void Update()
    {
        // Ubuntu에서 받은 메시지를
        // Unity 메인 스레드에서 UI에 출력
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
        Debug.Log(message);

        if (chatLog != null)
        {
            chatLog.text += message + "\n";
        }
    }


    private void OnDestroy()
    {
        // WebSocket 수신 작업 중단
        cancellationTokenSource?.Cancel();

        socket?.Dispose();
        cancellationTokenSource?.Dispose();

        socket = null;
        cancellationTokenSource = null;
    }
}