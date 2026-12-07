# vex-aim-tools
Programming framework for the VEX AIM robot.

## Choose a conversation provider

Install the updated platform requirements and launch Celeste. In the speech
listener, go to **Settings → Conversation provider**:

- **OpenRouter (default):** Set `OPENROUTER_API_KEY`. Pick an OpenRouter model in
  Settings, or set `CELESTE_OPENROUTER_MODEL` to change the startup model.
  Camera questions require a vision-capable model. The session meter reports
  OpenRouter generation and embedding charges when provided; it is not a limit.
- **OpenAI (direct):** Set `OPENAI_API_KEY`. Uses the devel branch's direct
  OpenAI model and hosted PDF search. Set both keys if you want to switch between
  modes without restarting Celeste.

The selection is shared across the running robot's listener tabs. Restarting
Celeste resets the provider to OpenRouter. Switching providers clears the
model's conversation history and document context; re-upload any documents you
still need. An already submitted request may finish on its original provider,
but its late reply is ignored.

OpenRouter mode makes no direct OpenAI API calls. It replaces OpenAI's hosted
PDF search with a local text index built from OpenRouter embeddings. Scanned
PDFs need OCR first. The default Google voice and the robot action loop are
unchanged. An explicitly selected OpenAI voice falls back to gTTS in
OpenRouter mode. If OpenAI moderation is required by the program, select
OpenAI: Celeste will not silently skip that moderation check.

## Authors

David Touretzky, Carnegie Mellon University

vex-aim-tools is derived from cozmo-tools, written by David Touretzky, which was in turn based on the Tekkotsu framework developed by Ethan Tira-Thompson and David Touretzky.

## Contributors

Niranjan Janardhanan added document upload support.

Boden Moraski wrote the safety section of the Celeste system prompt.

Duoduo Qian wrote the PyQT6 versions of the viewers, replacing the earlier OpenGL viewers.

Yuanzheng (Jack) Yu improved speech generation and added support for multiple text-to-speech systems.
