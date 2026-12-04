# vex-aim-tools
Programming framework for the VEX AIM robot.

## OpenRouter conversations and PDF search

Install the updated platform requirements and set `OPENROUTER_API_KEY` in your
environment, then launch Celeste. Conversation and PDF search use OpenRouter
when that key is set; no direct OpenAI key is needed for those features.
Celeste starts with the same default GPT model through OpenRouter. Set
`CELESTE_OPENROUTER_MODEL` to override it (for example, `openai/gpt-6.1-sol`).
To use the original direct OpenAI path and hosted PDF search, unset both
OpenRouter settings. The configured voice and optional OpenAI moderation
and speech settings are unchanged.

Upload a text PDF through the speech listener. Celeste embeds its text through
OpenRouter and keeps the searchable index in memory for the running robot
process. Answers use the selected model and can cite the PDF filename and page.
In the speech listener, open Settings and choose a suggested model or type an
OpenRouter model ID with autocomplete, then click Apply. The same PDF index
serves the selected model. The selection lasts until the robot process restarts.

The speech listener shows reported OpenRouter session spend. It includes
generation and document embeddings and resets when the robot process restarts.

## Authors

David Touretzky, Carnegie Mellon University

vex-aim-tools is derived from cozmo-tools, written by David Touretzky, which was in turn based on the Tekkotsu framework developed by Ethan Tira-Thompson and David Touretzky.

## Contributors

Niranjan Janardhanan added document upload support.

Boden Moraski wrote the safety section of the Celeste system prompt.

Duoduo Qian wrote the PyQT6 versions of the viewers, replacing the earlier OpenGL viewers.

Yuanzheng (Jack) Yu improved speech generation and added support for multiple text-to-speech systems.
