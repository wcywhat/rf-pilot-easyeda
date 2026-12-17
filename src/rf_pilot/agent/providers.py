"""Unified multi-vendor LLM provider adapter supporting 12+ global model vendors.

Uses lightweight `httpx` against standard OpenAI-compatible Chat Completions endpoints
(supported natively by Google Gemini, OpenAI, DeepSeek, Alibaba Qwen, Zhipu GLM,
Moonshot Kimi, ByteDance Doubao, MiniMax, xAI Grok, Mistral, and local Ollama),
plus a JSON tool-call fallback parser for smaller models.
"""

from __future__ import annotations

import json
import os
import re
import urllib.request
from dataclasses import dataclass, field
from typing import Any, Protocol


@dataclass(frozen=True)
class VendorPreset:
    vendor_id: str
    display_name: str
    base_url: str
    api_key_env: str
    default_model: str


VENDOR_PRESETS: dict[str, VendorPreset] = {
    "google": VendorPreset(
        "google",
        "Google Gemini",
        "https://generativelanguage.googleapis.com/v1beta/openai",
        "GEMINI_API_KEY",
        "gemini-2.5-flash",
    ),
    "openai": VendorPreset(
        "openai",
        "OpenAI",
        "https://api.openai.com/v1",
        "OPENAI_API_KEY",
        "gpt-4.1-mini",
    ),
    "deepseek": VendorPreset(
        "deepseek",
        "DeepSeek",
        "https://api.deepseek.com/v1",
        "DEEPSEEK_API_KEY",
        "deepseek-chat",
    ),
    "alibaba_qwen": VendorPreset(
        "alibaba_qwen",
        "阿里云通义千问 (Qwen)",
        "https://dashscope.aliyuncs.com/compatible-mode/v1",
        "DASHSCOPE_API_KEY",
        "qwen-plus",
    ),
    "zhipu_glm": VendorPreset(
        "zhipu_glm",
        "智谱 AI (GLM)",
        "https://open.bigmodel.cn/api/paas/v4",
        "ZHIPU_API_KEY",
        "glm-4-plus",
    ),
    "moonshot_kimi": VendorPreset(
        "moonshot_kimi",
        "月之暗面 Moonshot (Kimi)",
        "https://api.moonshot.cn/v1",
        "MOONSHOT_API_KEY",
        "moonshot-v1-8k",
    ),
    "bytedance_doubao": VendorPreset(
        "bytedance_doubao",
        "字节跳动豆包 (Volcengine Ark)",
        "https://ark.cn-beijing.volces.com/api/v3",
        "ARK_API_KEY",
        "doubao-1-5-pro-32k",
    ),
    "minimax": VendorPreset(
        "minimax",
        "MiniMax",
        "https://api.minimax.chat/v1",
        "MINIMAX_API_KEY",
        "MiniMax-Text-01",
    ),
    "xai_grok": VendorPreset(
        "xai_grok",
        "xAI (Grok)",
        "https://api.x.ai/v1",
        "XAI_API_KEY",
        "grok-3-mini",
    ),
    "mistral": VendorPreset(
        "mistral",
        "Mistral AI",
        "https://api.mistral.ai/v1",
        "MISTRAL_API_KEY",
        "mistral-large-latest",
    ),
    "anthropic": VendorPreset(
        "anthropic",
        "Anthropic Claude (OpenAI-Compat Proxy / Native)",
        "https://api.anthropic.com/v1",
        "ANTHROPIC_API_KEY",
        "claude-sonnet-4-20250514",
    ),
    "ollama_local": VendorPreset(
        "ollama_local",
        "Ollama Local Open-Weights",
        "http://127.0.0.1:11434/v1",
        "OLLAMA_API_KEY",
        "qwen2.5:14b",
    ),
}


@dataclass
class ToolCallItem:
    id: str
    name: str
    arguments: dict[str, Any]


@dataclass
class ChatTurnResponse:
    content: str
    tool_calls: list[ToolCallItem] = field(default_factory=list)
    prompt_tokens: int = 0
    completion_tokens: int = 0
    model_version: str = ""


class LLMProvider(Protocol):
    vendor_id: str
    model_name: str

    def chat(
        self,
        messages: list[dict[str, Any]],
        tools: list[dict[str, Any]],
    ) -> ChatTurnResponse: ...


def _extract_fallback_tool_calls(text: str) -> list[ToolCallItem]:
    """Fallback parser if a lightweight model writes JSON tool calls inside prose/code fences."""
    if not text:
        return []
    blocks = re.findall(r"```(?:json)?\s*(\{.*?\})\s*```", text, flags=re.DOTALL)
    candidates = blocks if blocks else [text.strip()]
    parsed_calls: list[ToolCallItem] = []
    for idx, cand in enumerate(candidates):
        if not (cand.startswith("{") and cand.endswith("}")):
            continue
        try:
            obj = json.loads(cand)
        except json.JSONDecodeError:
            continue
        if isinstance(obj, dict) and "tool" in obj and isinstance(obj.get("arguments"), dict):
            parsed_calls.append(
                ToolCallItem(
                    id=f"fallback_call_{idx}",
                    name=str(obj["tool"]),
                    arguments=obj["arguments"],
                )
            )
    return parsed_calls


class OpenAICompatProvider:
    """OpenAI-compatible Chat Completions provider working across 10+ global vendors."""

    def __init__(
        self,
        vendor_id: str,
        model_name: str | None = None,
        api_key: str | None = None,
        base_url: str | None = None,
        timeout_sec: float = 90.0,
        temperature: float = 0.1,
    ):
        preset = VENDOR_PRESETS.get(vendor_id)
        self.vendor_id = vendor_id
        self.model_name = model_name or (preset.default_model if preset else "")
        self.base_url = (base_url or (preset.base_url if preset else "")).rstrip("/")
        env_var = preset.api_key_env if preset else "OPENAI_API_KEY"
        self.api_key = api_key or os.environ.get(env_var) or ("ollama" if vendor_id == "ollama_local" else "")
        self.timeout_sec = timeout_sec
        self.temperature = temperature
        if not self.base_url or not self.model_name:
            raise ValueError(f"Vendor '{vendor_id}' requires base_url and model_name.")
        if not self.api_key:
            raise ValueError(
                f"Missing API key for vendor '{vendor_id}'. Set environment variable {env_var}."
            )

    def chat(
        self,
        messages: list[dict[str, Any]],
        tools: list[dict[str, Any]],
    ) -> ChatTurnResponse:
        url = f"{self.base_url}/chat/completions"
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
        }
        payload: dict[str, Any] = {
            "model": self.model_name,
            "messages": messages,
            "tools": tools,
            "tool_choice": "auto",
            "temperature": self.temperature,
        }
        req = urllib.request.Request(
            url,
            data=json.dumps(payload).encode("utf-8"),
            headers=headers,
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.timeout_sec) as resp:
            data = json.loads(resp.read().decode("utf-8"))

        choice = data["choices"][0]
        msg = choice["message"]
        content = msg.get("content") or ""
        raw_tcs = msg.get("tool_calls") or []

        tool_calls: list[ToolCallItem] = []
        for tc in raw_tcs:
            fn = tc.get("function") or {}
            raw_args = fn.get("arguments") or "{}"
            args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
            tool_calls.append(
                ToolCallItem(
                    id=str(tc.get("id") or f"tc_{len(tool_calls)}"),
                    name=str(fn.get("name") or ""),
                    arguments=args,
                )
            )
        if not tool_calls:
            tool_calls = _extract_fallback_tool_calls(content)

        usage = data.get("usage") or {}
        return ChatTurnResponse(
            content=content,
            tool_calls=tool_calls,
            prompt_tokens=int(usage.get("prompt_tokens") or 0),
            completion_tokens=int(usage.get("completion_tokens") or 0),
            model_version=str(data.get("model") or self.model_name),
        )
