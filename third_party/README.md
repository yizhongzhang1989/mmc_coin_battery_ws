# 未来的子模块位置

预留 nero_control、piper_control、robot_application_toolkit、industry_cv 目录，当前未添加任何子模块。相邻开发仓库仍在原位。

配置及检查见 `config/dependencies.json` 与 `scripts/dependencies.py`；迁移步骤见 `docs/development.md`。只在实际执行 git submodule add 后提交真实的 .gitmodules 和 gitlink，不用普通文件夹或符号链接假装子模块。
