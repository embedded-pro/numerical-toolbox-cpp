# Changelog

## [4.0.0](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v3.1.2...v4.0.0) (2026-12-30)


### ⚠ BREAKING CHANGES

* **license:** change MIT to a non-commercial license ([#401](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/401))
* toolbox code no longer builds at O3 with fast-math on its own. Consumers that want those optimizations pass them for whole translation units, e.g. -ffast-math -fno-finite-math-only.

### Features

* Add angle utilities, tridiagonal solver, friction compensation, symplectic integrators and motion profiles ([#355](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/355)) ([66b81e6](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/66b81e67a581fa8671a56c01f89ed30125cb27b3))
* Add cubic spline, damped pseudo-inverse, incremental QR least squares and SE(3) transform ([#357](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/357)) ([fd49d30](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/fd49d3001ce7463af8179a3f1c8fa12998011712))
* Add Levenberg–Marquardt and Goldfarb–Idnani active-set QP ([#358](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/358)) ([1f6d717](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1f6d7175ba6107627af7ad6092f973f00fb48e0b))
* Add SetPreviousOutput to PidIncrementalBase ([#328](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/328)) ([762b59e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/762b59ef15ea7d54bd6b703ff4bd75b25ae0c99f))
* **analysis:** Accept the bin phasor in GoertzelAlgorithm ([#360](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/360)) ([f2e74a4](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f2e74a49044d3f044d3858da9ae8e99ad06a5c15))
* **analysis:** Add mel filterbank and log-mel/MFCC front end ([#345](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/345)) ([c9fedc1](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c9fedc1d7d9ee2b924ba53b6c30d5e33451a6e4a))
* **controllers:** Add PidContinuous ([#392](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/392)) ([a7c14d0](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a7c14d06df7439c7db3561b9957fa0803323b287))
* **controllers:** Add PiIncremental, a velocity-form PI with back-calculation ([#376](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/376)) ([5852920](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5852920f76888af42419958bca533d3380242e7e))
* **estimators:** Add recursive instrumental variables ([#352](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/352)) ([9b37e08](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/9b37e0885d31a9e444739a5cfaa3bc004aad9d37))
* **estimators:** Add RunningLinearFit ([#374](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/374)) ([5789718](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/57897185238180e57add531b1c6ed6cf98290808))
* **filters:** Add gravity tilt and trust ([#393](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/393)) ([140c8b4](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/140c8b4bc5127d9a71e4b4f2ce34e0feedbabebf))
* **filters:** Add ParticleFilter (NT70) ([#369](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/369)) ([bf5cc90](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bf5cc90370575866dbddf7271fb44d46ae0954d0))
* **filters:** Add ResidualKalmanUpdate (NT74) ([#367](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/367)) ([b93d6e0](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b93d6e074d6aeee4f9395feb54429d55954ebd45))
* **filters:** Let ComplementaryFilter integrate over a measured interval ([#335](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/335)) ([1225b3c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1225b3c422beab93e0ff8fd7231f8d7e087f6da4))
* **math:** Add central finite-difference gradient-check test helper ([#344](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/344)) ([e024946](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e0249466c8afc3a3aa067343882bd1be696c431b)), closes [#341](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/341)
* **math:** Add SE2Transform (NT66) ([#366](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/366)) ([dc147fb](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/dc147fb8672e983e5935290b94cc45ff00cbee29))
* **math:** Add table-based FastSine, FastCosine and AccurateSineAndCosine ([#373](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/373)) ([3a63ab7](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3a63ab791e7217598b748b18942d007a6f0df59a))
* **math:** Diagonal matrices and diagonal products ([#383](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/383)) ([ef08d4d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ef08d4d8b8748600aba7c14423e3cbef8c7ab27e))
* **math:** Elementary rotations about the coordinate axes ([#384](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/384)) ([5a88e81](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5a88e81316b8b567527a2eb4c63e28ea1dba881c))
* **motion_profiles:** Plan a jerk-limited S-curve from a moving state ([#380](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/380)) ([7a73797](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7a73797764ec35ed593a96ea3142e496fc690932))
* **motion_profiles:** Plan a trapezoid from a moving state ([#379](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/379)) ([63218e3](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/63218e309dde86822384381a6ffa65170e7139ee))
* **optimization:** Add stateful SGD/momentum and Adam step optimisers ([#343](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/343)) ([69ff13e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/69ff13e719895b74b167c4742130442c6b96a857))
* **simulator:** Render every panel and chart through ui-cpp ([#332](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/332)) ([cff9616](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/cff9616b206352cbb89e786d4fef7aaca4a6350d))
* **simulator:** Render the FFT charts through ui-cpp ([#331](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/331)) ([09d8986](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/09d8986c7e67d6e3524b856859dcad1f222e012f))
* **solvers:** Add PointSetAlignment (NT67) ([#368](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/368)) ([182e068](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/182e068ef3239a585eb4beb47175945a724788a6))
* **solvers:** Support wide matrices in SVD; add roadmap items 53–65 ([#353](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/353)) ([adfc10d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/adfc10d342591df8e46a0b1f0a91329bc76023e0))


### Bug Fixes

* Brake a reversing trapezoid at the deceleration limit ([#399](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/399)) ([1cd968d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1cd968d061ce512e33018669f631e6b8b684254e))
* **build:** Propagate NumericalToolbox_ENABLE_OPTIMIZATIONS through numerical.math ([#346](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/346)) ([a551f47](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a551f47ab879d4728bffea3b269246807b9baa5c)), closes [#337](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/337)
* **cmake:** Force -Og Debug flags only in standalone builds ([#381](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/381)) ([c7bff11](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c7bff11886e828f9697ce0c121fa536d37266216))
* Scope the O3/fast-math pragma to each header instead of leaking it ([#347](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/347)) ([fbabe8f](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/fbabe8f8bd9f56b32ed9e72789e32f4d5023ceb3)), closes [#334](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/334)


### Miscellaneous

* Adopt embedded-agent-kit rules ([#385](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/385)) ([3ca0b57](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3ca0b5733a17cba62f6baa9dea532837be04543e))
* **license:** Change MIT to a non-commercial license ([#401](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/401)) ([f3f8568](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f3f8568852e146e8899676b30a0946e732e82c34))
* Sync embedded-agent-kit main ([#388](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/388)) ([06b534d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/06b534d8516b1f47e88d99215fc2fb0448223eee))
* Sync embedded-agent-kit v0.5.0 ([#389](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/389)) ([6ad7d90](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/6ad7d9006dfaef401329b05822f94bbe5bd4a2a2))
* Sync embedded-agent-kit v0.6.0 ([#390](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/390)) ([8032559](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/80325593f38ab468c0dd4864a5e5f0322525f12a))
* Sync embedded-agent-kit v0.7.0 ([#391](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/391)) ([af332fa](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/af332fa0475e75da60cc43536513cc6bf1674c7c))


### Build System

* **cmake:** Add numerical_toolbox_enable_embedded_optimizations ([#371](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/371)) ([0bec208](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/0bec208564427612aef958c4a4df47058261d6f4))
* **deps:** Bump gabrielfrasantos/embedded-devcontainer-cpp ([#378](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/378)) ([ceeaef1](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ceeaef1d56360785e6b773237c6cc5444797b9de))
* **deps:** Bump the patch-minor-action-updates group across 1 directory with 4 updates ([#351](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/351)) ([cc419d8](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/cc419d85c0d6bd8e221c93e1a615319e317c2b10))
* **deps:** Bump the patch-minor-action-updates group across 1 directory with 4 updates ([#397](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/397)) ([3c90a31](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3c90a31306867e1f6d3928761ce29073f964516d))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#330](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/330)) ([7d1e7de](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7d1e7de61371043eb4783834413855710292dd29))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#333](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/333)) ([bd29584](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bd2958427f44847bfd5a97565af598240997bee7))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#336](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/336)) ([de14e02](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/de14e024dd7f5637c536e0114dbb08282107b2be))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#365](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/365)) ([ab6e9fd](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ab6e9fd30e777951f21fea59fcb77375d7be8830))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#382](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/382)) ([f9a063b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f9a063b5ace0f3bc17a523fcd861cdc230dba760))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#326](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/326)) ([c580f38](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c580f38ccc835c0b8cd2286f3e1d9c3d99b713cd))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#377](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/377)) ([80146bf](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/80146bfbe26c18ddffbad18b23dccd48fa0b8ea5))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#387](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/387)) ([b3ae811](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b3ae8117bee4097465499d248a247ca5dad7891e))


### Performance Improvements

* Make interface destructors protected and non-virtual ([#361](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/361)) ([8485c35](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/8485c35a281a0f404d550f6bfdf6c69ce9a0d519)), closes [#359](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/359)
* **math:** Build matrix results without zero-filling them first ([#349](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/349)) ([e36d52a](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e36d52ad0a7b478af25bc9e542920b22baa7a70b))
* **math:** Reduce angles without fmod ([#372](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/372)) ([5c79114](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5c7911433592336d1b29a5cd513738448cdef685))
* Stop setting optimization options per header and per function ([#348](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/348)) ([31c7ac9](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/31c7ac9b46b6a89a201a59bad5fed551ba715699))

## [3.1.2](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v3.1.1...v3.1.2) (2026-09-05)


### Bug Fixes

* **solvers:** Propagate factorization and convergence failure ([#325](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/325)) ([9b94f7c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/9b94f7ce1361de781faed82f6943331cda5e1e24))


### Miscellaneous

* Reuse emil qemu runtime ([#296](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/296)) ([a8c9e07](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a8c9e07a8934af115ffe8429b7424d07c0da7502))


### Build System

* **deps:** Bump github/codeql-action/upload-sarif ([#292](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/292)) ([b550738](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b5507389534d9d23ae59d3ba708d1d99a9963185))
* **deps:** Bump github/codeql-action/upload-sarif ([#295](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/295)) ([0ba1aec](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/0ba1aec54372c66175a8f3060fad360ec69544a1))
* **deps:** Bump github/codeql-action/upload-sarif ([#297](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/297)) ([2f47932](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2f479320d805a1f9f35ebe4afaaeeded48913a94))
* **deps:** Bump oxsecurity/megalinter/flavors/c_cpp ([#293](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/293)) ([24799a5](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/24799a5cbe1e4fa7de6082e972bddb0e2f8dd363))

## [3.1.1](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v3.1.0...v3.1.1) (2026-08-16)


### Bug Fixes

* Use scale-invariant convergence tolerance in DARE solver ([#288](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/288)) ([#289](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/289)) ([7524ab1](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7524ab123cee292cc5d02c760b62422e82b46f45))

## [3.1.0](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v3.0.0...v3.1.0) (2026-08-14)


### Features

* Add deadbeat controller ([#271](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/271)) ([69b491c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/69b491cd1a6fe012a5ddc8ede18776398e95e6a1))


### Bug Fixes

* **adrc:** Add 3-arg Compute for actuator saturation anti-windup ([#276](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/276)) ([#282](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/282)) ([dbd43ec](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/dbd43ec4c9e8c7737dddd48768227bbfd2d2f8ab))
* **adrc:** Guard ESO against forward-Euler instability with order-aware precondition ([#280](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/280)) ([7809292](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/780929232c188655432a11cba56a067a5e05f2c6))
* **controllers:** Allow stateful feedforward in Feedforward2Dof ([#277](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/277)) ([#281](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/281)) ([13fba55](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/13fba550207192e845ddda65eccbf1e2f73d7803))
* **controllers:** Apply N-bar precompensator in DeadbeatControl for unity DC gain ([#283](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/283)) ([8c0ea7c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/8c0ea7c4c5199e0fd33060267fb3e0d6c8ff0b4f))
* Correct issues 257 to 259 ([#285](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/285)) ([1cf95af](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1cf95af6d855cc9320b5f7dc717687a6a6a7fcb9))
* Dp45, matrix init, feedlin, dare and statistics ([#272](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/272)) ([d89092b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d89092b3bbb446914b40a3ceb3852536e5cc4d31))
* **lqr:** Forward MaxIterations through Lqr and IntegralStateFeedbackLqi ([#279](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/279)) ([79e2fdc](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/79e2fdcf8cb25b682b10fcb0c4626c8c8b16b5e0))
* Resolve issues 251, 252, and 253 ([#287](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/287)) ([0ca7e98](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/0ca7e985e053af5cdc8326fefd89af107286dd01))
* Resolve issues 254-256 and sonar findings in MPC, IIR, Matrix ([#286](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/286)) ([c8b2636](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c8b2636b55dcc4d99f334fa43f8008809fd4918d))
* Resolve issues 260 to 267 ([#284](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/284)) ([666d21a](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/666d21a25f7c79357b4c5315673ab2a42f550fa0))


### Build System

* **deps:** Bump github/codeql-action/upload-sarif ([#268](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/268)) ([b522174](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b5221740917a1c9e640552f9b90cea18fde80a2d))

## [3.0.0](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v2.0.0...v3.0.0) (2026-08-09)


### ⚠ BREAKING CHANGES

* remove neural networks and move to its own repo ([#241](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/241))
* add math custom layer ([#238](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/238))

### Features

* Add algorithm test-strategy metrics reference ([#194](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/194)) ([7776172](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7776172d117fd4a2a3043748f885d646f111b253))
* Add alpha beta filter ([#171](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/171)) ([c12de89](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c12de89e29401bbfc91fa337a9c5e3747626a3da))
* Add backstepping controller ([#217](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/217)) ([8796890](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/87968904ff1b39a6f72ff02906f19d775084b0fe))
* Add bang bang controller ([#167](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/167)) ([fc4d550](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/fc4d55009a2126028deaf85fb809de08b06360cd))
* Add bayesian opmization ([#138](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/138)) ([dbf40cc](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/dbf40cc34e69e6236a2751cfbc49acb3b2606953))
* Add biquad filter ([#190](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/190)) ([1329284](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1329284c310ddfed883b1ff67b80b0da779337c3))
* Add booklet generator ([#208](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/208)) ([7d5f1ee](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7d5f1ee4f8ad46358e46853e98dd06d1e101550b))
* Add cascade integrator filter ([#177](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/177)) ([bb43d57](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bb43d57b35c0bf392a4c529f5fb1e666a23bb289))
* Add complementary filter ([#172](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/172)) ([e31a58b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e31a58bf16778a58415a2ff4b48b7920155be68b))
* Add consistency metrics ([#198](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/198)) ([6cc9632](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/6cc963223a735b4f28197bace81e8be1c456611c))
* Add continuous to discrete impl ([#204](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/204)) ([09c8786](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/09c8786f9d10359fb5a74bf1a1d0540e94eed0a5))
* Add controllability and observability ([#184](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/184)) ([1f02348](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1f023484572a5dbb315af290112a6e7b5ef57c34))
* Add convolution and correlation ([#174](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/174)) ([ffd17bb](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ffd17bbb68a3284274908c1232844c0b196416e2))
* Add cordic ([#183](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/183)) ([cab893e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/cab893e1e742d4c60d0a7236fadbfac1d7683ab1))
* Add disturbance observer ([#209](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/209)) ([ccaa53e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ccaa53efe8739f39e7c7a7548125fa0055693013))
* Add disturbance rejection ([#210](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/210)) ([9f06f01](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/9f06f019ebd79a11d24ba3a8ba61235ec89c3652))
* Add exponential moving average filter ([#164](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/164)) ([4db3f6f](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/4db3f6fafcc1b36f46424a3d729b947288c05fcd))
* Add feedback linearization ([#216](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/216)) ([7ca1c09](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7ca1c09fbc76aabd4e46fc70b824e47f70c9a937))
* Add feedforward controller ([#170](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/170)) ([d59132b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d59132b00e194b10c2e91827314cdb9e3587fe94))
* Add gain scheduled controller ([#173](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/173)) ([13b9f97](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/13b9f9791d436a5d820d8594d5169ecb1c0307e2))
* Add goertzel algorithm ([#176](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/176)) ([88cf102](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/88cf102aa030c78c48d9c249d46b11cac41a8e48))
* Add h infinite implementation ([#222](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/222)) ([5c73370](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5c733701495e6da8780b0953590e888e64e6a27d))
* Add hilbert transform ([#211](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/211)) ([e2de49a](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e2de49ae265debf46ad467dfba07cd47449826e8))
* Add iir filter design ([#221](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/221)) ([44c7da9](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/44c7da9d7db99a951acfe9c9363431a5ac187a40))
* Add jacobi eigen solver ([#218](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/218)) ([43628d7](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/43628d77b7330da6fa673d8369b56c58671fed67))
* Add lead lag compensator ([#180](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/180)) ([a817996](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a8179966b31de97b4ca5151f7a48dd98cadc8d3d))
* Add lms adaptive filter ([#182](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/182)) ([7e72637](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7e726379d540c700e6ff62a288f6acc180e7c20a))
* Add lqi controller ([#189](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/189)) ([2e933fb](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2e933fb8019cb6c63502f96b40438f7e4ff10225))
* Add lu decomposition ([#201](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/201)) ([2033356](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2033356839e04f060acc884e794b94f5d7e016d2))
* Add luenberger observer ([#181](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/181)) ([d06f6ac](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d06f6ace49abb7ad602d14a6eedae4ea2baddf52))
* Add lyapunov sylvester ([#203](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/203)) ([e0b3ce4](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e0b3ce4e30ef2744208d1f74e46f1b6a03d49526))
* Add madgwick and mahony AHRS algorithm ([#206](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/206)) ([3992b55](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3992b55012ac1bbb3075d9a3580988e6dc811dec))
* Add math custom layer ([#238](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/238)) ([2a5f046](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2a5f0461ed47b14bf8737903044800e9316dc396))
* Add matrix exponential ([#202](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/202)) ([e3f73ac](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e3f73aca94e74fa2a119ba9af2b1060fb9ebb7ab))
* Add median filter ([#169](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/169)) ([d4d5912](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d4d59126dc152141097610a18ea6243f9e669308))
* Add model reference adaptive control ([#223](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/223)) ([7a21cbb](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7a21cbb096bcf508c19f7c180cdf2d68868c6946))
* Add moving average filter ([#165](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/165)) ([ed9b147](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ed9b1477d3bf5d6465f7df8099e3714b146d2de0))
* Add notch filter ([#179](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/179)) ([cbda3ab](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/cbda3abb54d63eab50e83916fab1744db307b5c5))
* Add polynomial least-squares fitting ([#175](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/175)) ([852d0f7](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/852d0f7279d492dda279f428a6484293cb3328ea))
* Add qemu for cortex m4 and m7 ([#239](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/239)) ([af3b2f5](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/af3b2f5e44715e8919f18985cde0065cb7847668))
* Add qr decomposition ([#200](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/200)) ([52c7ed8](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/52c7ed835935ba8a17f69a8ec6bd9b677c5f13b2))
* Add quartenion ([#178](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/178)) ([f5c0569](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f5c0569309effedccec955b5ff00add634325650))
* Add real fft ([#188](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/188)) ([2e74f70](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2e74f70f88af9c6c0a5c8f6900698f47c1a30c1d))
* Add rungekutta algorithm ([#187](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/187)) ([5a71ef2](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5a71ef2bf3ef2f66b789a32629177bc85f00ccbb))
* Add saturation rate limiter ([#166](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/166)) ([551547a](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/551547a43105ac8ac1f0668a8bf50485cd97a62d))
* Add savitzky golay filter ([#185](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/185)) ([825e94e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/825e94e73ff8d4e8422f7eaec60860383824062e))
* Add signal detectors ([#168](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/168)) ([ade498b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ade498b9f4d8316bcdb0e5295ce901f3a1ef68cd))
* Add smc robust control ([#207](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/207)) ([4256f8d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/4256f8d2d96cfa4c4e646921b8e85b489566067f))
* Add spectral radius ([#197](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/197)) ([dcbd55c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/dcbd55cbab699c9c4a74ea1b561b85c5c03a7fa8))
* Add square root info kalman filter ([#215](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/215)) ([ffc0ca9](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ffc0ca981db078c424782e7456ba46c47fce4015))
* Add svd algo ([#219](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/219)) ([8fbc761](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/8fbc761bb95a9e46a9c14d3934c3f62b2f433be9))
* Add trasnfer function to state spaces conversion ([#205](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/205)) ([384c739](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/384c7397d875ab8e7ecd8f88e7938de1bf21d8b3))
* Add wavelets ([#212](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/212)) ([33bfc3e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/33bfc3ef36aa3faf2a32037077890657c6b0a160))
* Improve active filters ([#240](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/240)) ([3cd78e8](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3cd78e88fbb6a802c4ba5d4be8c1f83695f24de9))
* Improve control analysis ([#226](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/226)) ([87a70dd](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/87a70dd64eaf63a44bb8ab0914312920ff1199de))
* Improve controllers ([#244](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/244)) ([19af7fb](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/19af7fb0a1722423f409fe966cccd8a0c6849c02))
* Improve fir and iir filters ([#237](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/237)) ([48e80e3](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/48e80e37a672b1929df3f3e3e37f10b2dc8f77a9))
* Improve offline estimators ([#235](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/235)) ([15e3299](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/15e3299455891760119610e033519365ef94dbb5))
* Improve optimizers ([#236](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/236)) ([7bad9f0](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7bad9f01f18ea3b17628cf27c649d9ab9f1eed8d))
* Improve robustness and modernize math algorithms ([#227](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/227)) ([0085f98](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/0085f9866aa73a5e064f6cc187d8087f52485d0f))
* Improve solvers ([#233](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/233)) ([5bb079a](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/5bb079ad12d90ca48a90ec62487fc93fb8d712b8))
* Improving analysis subset ([#225](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/225)) ([3c0b97b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3c0b97b926b6cd07f50eda933cae9d404bd0df7e))
* Introduce LQG and State spaces ([#143](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/143)) ([85a9bba](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/85a9bba50ded19899e5eabd0bfa47e559c7b26e0))
* Remove neural networks and move to its own repo ([#241](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/241)) ([f4243aa](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f4243aa0a640c05d2c3805ccbec26790ab280dcf))
* Total least squares ([#220](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/220)) ([e232aa0](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e232aa08b6f61e47427591683d9477b1944a029a))


### Miscellaneous

* Add agent to refactor old code ([#199](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/199)) ([2e24bb6](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2e24bb631208eceac880d4278789d983276d7f48))
* Add caveman ([#154](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/154)) ([ab70e5b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ab70e5b8426b2f598d783b93dcae5a5c33abf51d))
* Add inverse kinematics ([#136](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/136)) ([36ff77e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/36ff77e5ee95f7b9a62e51b4be5bce01fae2e4af))
* Add matrix norms ([#196](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/196)) ([bc51f7c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bc51f7c734d8d1954bac669c811aa0b17388d570))
* Add metrics for libraries ([#195](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/195)) ([b61f468](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b61f468acf26523120250e1ba2c7c6d2ffe72fdb))
* Add new structure ([#113](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/113)) ([fca4c0d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/fca4c0d3f16fb696441fe9b413ef2279e2a57ccf))
* Improve ai agents and add roadmap ([#163](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/163)) ([facda22](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/facda224fbb35135da7db3cd9284f524e0326b44))
* Improve gui ([#119](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/119)) ([cb6187b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/cb6187b8143cd34895372b7d9038c1e6c52b26c6))
* Include missing simulators ([#116](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/116)) ([8154c04](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/8154c043c7895051e5811313911e22207123b3d3))
* Increase agent robustness ([#224](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/224)) ([453c52b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/453c52b8db68eb95a9fe40fed72d7e92f602a18a))
* Increase coverage ([#245](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/245)) ([32cc6af](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/32cc6afcd7910db4a23e2c2821469470774e03c7))
* Lqr simulator ([#95](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/95)) ([87a1aa9](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/87a1aa9aa06c8c3996a31d22f92918cd8742376b))
* Relocate manipulator roadmap specs to robotics, generalize feedback linearization ([#214](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/214)) ([45d3be2](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/45d3be27d88a8502a65fa6951809287f2983fe8f))
* Revert "chore: add caveman" ([#155](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/155)) ([db58f39](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/db58f39e60fc12a52b23aad9cd3c7f84ab6e30da))


### Build System

* **deps:** Bump actions/checkout from 6.0.3 to 7.0.0 ([#158](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/158)) ([62d387c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/62d387cd65c40af4ad158308f6a016a4549f0203))
* **deps:** Bump actions/deploy-pages from 4.0.5 to 5.0.0 ([#229](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/229)) ([d024be2](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d024be22ae0832fcbaccd32ece1b0384d4a47395))
* **deps:** Bump actions/setup-python from 6.3.0 to 7.0.0 ([#186](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/186)) ([ed3be40](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ed3be400e2c9a267f80395cb43c2e7986e36004e))
* **deps:** Bump actions/upload-artifact from 4.6.2 to 7.0.1 ([#230](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/230)) ([6d6eb94](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/6d6eb94766815e88ca5211b8cc324b77173d4f75))
* **deps:** Bump actions/upload-pages-artifact from 3.0.1 to 5.0.0 ([#231](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/231)) ([57b79a0](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/57b79a0f6e9398823820cd73d6f1d3a18df5af7b))
* **deps:** Bump gabrielfrasantos/embedded-devcontainer-cpp ([#147](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/147)) ([b0361c1](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/b0361c1f25fcafcdc1f862cb025a041103413ebe))
* **deps:** Bump gabrielfrasantos/embedded-devcontainer-cpp ([#149](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/149)) ([a6bc91c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a6bc91c0cb36152d306e26fd53854fb2f760608c))
* **deps:** Bump gabrielfrasantos/embedded-devcontainer-cpp ([#152](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/152)) ([3fe736c](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3fe736c3afbd0d460403c93b286a724d51c4d221))
* **deps:** Bump gabrielfrasantos/embedded-devcontainer-cpp ([#192](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/192)) ([f92a225](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/f92a225c38fa04d142eecdec124ca46c1a6e6dcd))
* **deps:** Bump github/codeql-action ([#142](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/142)) ([9e1145e](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/9e1145e93138a1cb6e6e815616219d4dbf9ce937))
* **deps:** Bump github/codeql-action ([#150](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/150)) ([90d97a3](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/90d97a302cee21de96a3ad0f79583d1a5176f854))
* **deps:** Bump github/codeql-action ([#156](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/156)) ([871b7ce](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/871b7ce7680c303d66ecad4bfbb49a1c35ee0ab2))
* **deps:** Bump github/codeql-action/upload-sarif ([#228](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/228)) ([3768115](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/37681150e044c6cd31ebff59a82012df1cfe29f7))
* **deps:** Bump googleapis/release-please-action from 4.4.1 to 5.0.0 ([#145](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/145)) ([e48d9d6](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e48d9d6f70ea67734a07bc46aca9ed46730db951))
* **deps:** Bump softprops/action-gh-release from 2.0.9 to 3.0.2 ([#232](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/232)) ([7e29577](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/7e295779b5f04804345bd667c8e368d540b873aa))
* **deps:** Bump the patch-minor-action-updates group across 1 directory with 2 updates ([#146](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/146)) ([a387759](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/a387759c57d5b6ee25725a1650c50546debdc007))
* **deps:** Bump the patch-minor-action-updates group across 1 directory with 2 updates ([#162](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/162)) ([bab29ac](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bab29ac3d1dff52603bbc1ce8fb5c36339752661))
* **deps:** Bump the patch-minor-action-updates group across 1 directory with 4 updates ([#160](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/160)) ([45e59b7](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/45e59b7eac37c6791a5d9c4645de935a458c6668))
* **deps:** Bump the patch-minor-action-updates group with 2 updates ([#151](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/151)) ([ad34da1](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/ad34da156700c33f2c38547c49ea317c1fcb444d))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#129](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/129)) ([bd50760](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/bd50760fd8e518faa7e2078c2426d85f8ac2f661))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#141](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/141)) ([c940780](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/c9407802cbcbeeb25627efcd1a8a0b9c17d50388))
* **deps:** Bump the patch-minor-action-updates group with 3 updates ([#148](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/148)) ([e867959](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/e867959adf0a8191471b7d802852690e14955357))

## [2.0.0](https://github.com/embedded-pro/numerical-toolbox-cpp/compare/v1.0.0...v2.0.0) (2026-03-24)


### ⚠ BREAKING CHANGES

* controllers refactored ([#57](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/57))

### Features

* Add dynamics ([#97](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/97)) ([d308931](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/d308931df5e2a8b7b52a98afaae9af4557ef9b32))
* Add LQR controller ([#89](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/89)) ([dff0d71](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/dff0d71f0262e948c902b9ad545773398484d705))
* Add mpc controller ([#104](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/104)) ([9ce0c04](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/9ce0c04e098bb9a64f9e6314be955ca503ed4fcf))
* Add psd simulator ([#92](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/92)) ([3399820](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/3399820e98909a402a56024b6cb905c99cef3292))
* Add rls ([#80](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/80)) ([0ed488b](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/0ed488b957ffe6d3ae58a80888b12fa33e31ce17))
* Controllers refactored ([#57](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/57)) ([2a420e9](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/2a420e9464540b6271622f9ceb9142eb38d07f03))
* Improve and extend kalman filter ([#100](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/100)) ([31f6cf8](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/31f6cf89b75f21287e16be45716156530a22c363))
* Integration test folder ([#30](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/30)) ([1f7810d](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/1f7810de8f85e9a6493d9956e28b4d5fab0ecfa3))


### Bug Fixes

* Sonarqube issues ([#67](https://github.com/embedded-pro/numerical-toolbox-cpp/issues/67)) ([6079480](https://github.com/embedded-pro/numerical-toolbox-cpp/commit/60794803f9ff099cc2e52ffcb752fb2a62282d8d))

## 1.0.0 (2025-08-24)


### Features

* Add clarke and park transforms ([#3](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/3)) ([d65b512](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/d65b512c7653442229ce4a8291dce8a04ce35767))
* Add estimators AR, MA (Yule Walker and Linear Regression) ([#18](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/18)) ([45233c5](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/45233c569bc47d14b0b077775ecff1311f188ef9))
* Add interfaces and QNumber ([#1](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/1)) ([9749168](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/9749168b82b18871280f34626c732758356e13b5))
* Add matrix ([#9](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/9)) ([dc5808b](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/dc5808b4337f2bfe0ee10eeb1791d334aa4f961b))
* Add neural network ([#27](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/27)) ([118b181](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/118b18162f0549363c09a5cde947e5d69dfce1ed))
* Add space vector modulation ([#7](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/7)) ([e2c1b37](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/e2c1b3719d3c45ab94cd3dd679f69ca21c590c0f))
* Add statistics ([#24](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/24)) ([35d4373](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/35d4373d605608171fcaaaadb3ee7526eaacd66e))
* Discrete cosine transform ([#26](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/26)) ([35b6a70](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/35b6a70aed90767a0bd3f3a0c59bc971d63134ca))
* Extend unit tests for clarke and park transforms ([#6](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/6)) ([d71ae22](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/d71ae22fd1534f7d523a0faa0d84ed58cfb6fcb7))
* Introduce fft, psd and window ([#2](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/2)) ([7aa501e](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/7aa501ebd7a6128241c2a478e6f584535bd99f03))
* Introduce fir and iir filters ([#4](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/4)) ([0168be7](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/0168be7d8b44f6c23cfce27a98d8f87de9aed267))
* Kalman filter ([#15](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/15)) ([f630a03](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/f630a038ddfac4e05533159b669b4d76f73506c9))


### Bug Fixes

* Ci ([#13](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/13)) ([c9e3d65](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/c9e3d656a23f4ada2f76aae34ff6f24384ef819a))
* Pid ([#12](https://github.com/embedded-pro/embedded-numerical-toolbox/issues/12)) ([5b0e710](https://github.com/embedded-pro/embedded-numerical-toolbox/commit/5b0e710cc11eb26a2b24175edb3cfa8867890fd8))
