# 第三方源码许可与历史检出说明

本次补充仅适用于下列四份源码。四份文件均与固定上游逐字节一致，修改状态为 UNMODIFIED，原版权声明保留。完整哈希、来源URL及检索证据见 licenses/THIRD_PARTY_MANIFEST.json。

|本地文件|上游版本|许可证|
|---|---|---|
|runs/nav_contract_01/source/theta_star.cpp|f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501|Apache-2.0|
|runs/nav_contract_01/source/simple_smoother.cpp|f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501|Apache-2.0|
|runs/nav_contract_01/source/controller.cpp|b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a|Apache-2.0|
|runs/nav_contract_01/source/pid.cpp|b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a|Apache-2.0|

官方完整文本为 licenses/Apache-2.0.txt，来源 https://www.apache.org/licenses/LICENSE-2.0.txt 。
上游原始许可证分别保存为 licenses/upstream/nav2_LICENSE 和 licenses/upstream/pb_controller_LICENSE。Nav2根LICENSE是多许可证说明，其两个package.xml的Apache-2.0声明已分别保存。该文件许可结论不能推广至Nav2整个仓库。

NOTICE检索使用固定commit的完整codeload归档，保存文件列表、归档SHA256及检索规则。GitHub tree API首次返回HTTP403限流，因此改用官方完整源码归档。两仓库均未检出独立NOTICE或NOTICE.*，未生成任何冒充上游的NOTICE。版权人以四份源码原始文件头为准。

## 历史检出限制
许可证补充不改变历史树。以下提交及相应旧bundle被独立使用时，缺少本次完整许可证补充。分发这些版本时须同时附带本目录、本文及机器清单，或使用包含本次整改的后续提交。旧归档保持原样，不能称其已被追溯修复。

- 36b01a0c33954a6d694e7eb8e8cb1baa0891daf9
- 09b952d22fee2b4cbb4e1759e43246f16ce35afe
- c293d7a4bb6674bca571f2ea4e8586daca56efbd
- 7d4c064e2e3f4a04898121b520055e76c953978b

## 待维护者确认
- [ ] 确认本次四份源码对应许可材料及NOTICE检索范围。
- [ ] 确认向原私有仓库分发的历史范围，以及旧版本独立交付时随附本补充材料的安排。
- [ ] 核对原远程审核中的敏感信息及资产范围。先前仅检测到1436字节场景引用层，未据此授予外部CAD或场地资产再分发权限。

本次技术材料缺口已补齐。四份文件范围内没有发现额外未知许可证。完整历史资产授权并未因本补充自动获得。维护者签核留空，负责人由仓库维护者xkddyl指定。本轮仅许可证整改，GitHub推送须按原上传审核范围执行。
