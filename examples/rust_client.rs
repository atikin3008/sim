// Cargo dependencies:
// tokio = { version = "1", features = ["macros", "rt-multi-thread"] }
// tokio-tungstenite = "0.21"
// futures-util = "0.3"
// serde_json = "1"

use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio_tungstenite::connect_async;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let url = url::Url::parse("ws://localhost:8765")?;
    let (ws_stream, _) = connect_async(url).await?;
    let (mut write, mut read) = ws_stream.split();

    // Receive initial info
    let info_text = match read.next().await {
        Some(Ok(msg)) if msg.is_text() => msg.into_text()?,
        _ => return Err("Did not get info message".into()),
    };
    let info: Value = serde_json::from_str(&info_text)?;
    println!("Info: {}", info);
    let names = info["actuator_names"]
        .as_array()
        .ok_or("missing actuator_names")?
        .iter()
        .map(|v| v.as_str().unwrap_or_default().to_string())
        .collect::<Vec<_>>();

    let idx = |name: &str| -> Result<usize, Box<dyn std::error::Error>> {
        names
            .iter()
            .position(|n| n == name)
            .ok_or_else(|| format!("Actuator not found: {}", name).into())
    };

    let mut send_set_index = |name: &str, value: f64| {
        let payload = json!({
            "type": "set_index",
            "index": idx(name)?,
            "value": value
        });
        async {
            write.send(tokio_tungstenite::tungstenite::Message::text(payload.to_string())).await?;
            Ok::<(), Box<dyn std::error::Error>>(())
        }
    };

    let mut send_step = |n: i64| {
        let payload = json!({ "type": "step", "n": n });
        async {
            write.send(tokio_tungstenite::tungstenite::Message::text(payload.to_string())).await?;
            Ok::<(), Box<dyn std::error::Error>>(())
        }
    };

    // Car forward
    for wheel in ["wheel_fl_motor", "wheel_fr_motor", "wheel_rl_motor", "wheel_rr_motor"] {
        send_set_index(wheel, 0.8).await?;
    }
    // Humanoid lean
    send_set_index("torso_pitch_act", 0.2).await?;
    // Quad lift
    for rotor in ["quad_t1", "quad_t2", "quad_t3", "quad_t4"] {
        send_set_index(rotor, 12.0).await?;
    }
    // Step for ~1s
    send_step(200).await?;

    // Read one response (state/ack)
    if let Some(Ok(msg)) = read.next().await {
        if msg.is_text() {
            println!("Server reply: {}", msg.into_text()?);
        }
    }

    Ok(())
}
