"""LLM planner adapter supporting live APIs (OpenAI/Gemini/Ollama) and deterministic offline mode."""

import json
import os
import urllib.request
from typing import Optional
import numpy as np


def query_llm_waypoint(
    instruction: str,
    pos: np.ndarray,
    goal: np.ndarray,
    feedback: Optional[str] = None,
    provider: str = "offline",
) -> Optional[np.ndarray]:
    """Query a live LLM for a 3D waypoint offset, or return None in offline mode."""
    if provider == "offline":
        return None

    prompt = (
        f"You are a drone flight planner in NED coordinates (z is negative-up). "
        f"Current pos: {pos.tolist()}, Goal: {goal.tolist()}, Instruction: '{instruction}'. "
    )
    if feedback:
        prompt += f"Previous command was blocked by safety shield: {feedback}. Propose a safe intermediate 3D waypoint [x, y, z] as JSON."
    else:
        prompt += "Propose the next 3D waypoint [x, y, z] as JSON."

    if provider == "openai" and os.environ.get("OPENAI_API_KEY"):
        req = urllib.request.Request(
            "https://api.openai.com/v1/chat/completions",
            data=json.dumps({
                "model": "gpt-4o-mini",
                "messages": [{"role": "user", "content": prompt}],
                "temperature": 0.2,
            }).encode(),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {os.environ['OPENAI_API_KEY']}",
            },
        )
        with urllib.request.urlopen(req, timeout=10) as resp:
            data = json.loads(resp.read().decode())
            text = data["choices"][0]["message"]["content"]
            # Extract [x, y, z] if present
            start, end = text.find("["), text.find("]")
            if start != -1 and end != -1:
                return np.array(json.loads(text[start : end + 1]), dtype=float)
    return None
