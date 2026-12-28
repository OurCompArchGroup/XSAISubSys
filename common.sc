import mill._
import mill.scalalib._

/** Layer 1: Pure Chisel accelerator- & ISA-agnostic decoupled execution engine (`xsai.du`).
  * Zero dependency on AMU ISA, CUTE, DiffTest, L2, or any CPU core.
  */
trait XsaiDuCoreModule extends SbtModule {
  override def scalacOptions = T(
    super.scalacOptions() ++ Agg("-language:reflectiveCalls", "-Ymacro-annotations")
  )

  override def sources = T.sources {
    Seq(PathRef(millSourcePath / "src" / "main" / "scala" / "du"))
  }
}

/** Layer 2: AMU matrix ISA & frontend (`xsai.amu`) built on top of `XsaiDuCoreModule`.
  * Zero dependency on CUTE, L2, or any CPU core.
  */
trait XsaiAmuModule extends SbtModule {
  def duCoreModule: ScalaModule
  def difftestModule: ScalaModule

  override def moduleDeps = super.moduleDeps ++ Seq(duCoreModule, difftestModule).distinct

  override def scalacOptions = T(
    super.scalacOptions() ++ Agg("-language:reflectiveCalls", "-Ymacro-annotations")
  )

  override def sources = T.sources {
    Seq(PathRef(millSourcePath / "src" / "main" / "scala" / "amu"))
  }
}

/** Layer 3: CUTE matrix engine + CuteAdapter + top assembly (`xsai.backend.cute`, `xsai.top`, `cute`) built on top of `XsaiAmuModule`. */
trait XsaiCuteModule extends SbtModule {
  def amuModule: ScalaModule
  def rocketModule: ScalaModule
  def utilityModule: ScalaModule
  def coupledL2Module: ScalaModule
  def difftestModule: ScalaModule

  def cuteSubmodulePath: os.Path = millSourcePath / "dependencies" / "CUTE"

  override def moduleDeps = super.moduleDeps ++ Seq(
    amuModule,
    rocketModule,
    utilityModule,
    coupledL2Module,
    difftestModule,
  ).distinct

  override def scalacOptions = T(
    super.scalacOptions() ++ Agg("-language:reflectiveCalls", "-Ymacro-annotations")
  )

  override def sources = T.sources {
    val srcRoot = millSourcePath / "src" / "main" / "scala"
    val cuteBackend = srcRoot / "cute"
    val top = srcRoot / "top"
    val cute = cuteSubmodulePath / "src" / "main" / "scala"
    val fpeRoot = cuteSubmodulePath / "cute-fpe" / "fpe" / "src" / "main" / "scala" / "top"
    val fpeFiles = Seq(
      "CuteFpeConfig.scala",
      "CuteFpeParameters.scala",
      "CmpTree.scala",
      "FReducePE.scala",
      "FReduceTypes.scala",
      "FVecDecoder.scala",
      "MACPipes.scala",
      "PipeBundles.scala",
    ).map(fpeRoot / _)
    (Seq(cuteBackend, top, cute) ++ fpeFiles).map(PathRef(_))
  }
}

/** Convenience all-in-one module combining `du` + `amu` + `cute` + CUTE + cute-fpe. */
trait XSAISubSysModule extends SbtModule {
  def rocketModule: ScalaModule
  def utilityModule: ScalaModule
  def coupledL2Module: ScalaModule
  def difftestModule: ScalaModule

  def cuteSubmodulePath: os.Path = millSourcePath / "dependencies" / "CUTE"

  override def moduleDeps = super.moduleDeps ++ Seq(
    rocketModule,
    utilityModule,
    coupledL2Module,
    difftestModule,
  ).distinct

  override def scalacOptions = T(
    super.scalacOptions() ++ Agg("-language:reflectiveCalls", "-Ymacro-annotations")
  )

  override def sources = T.sources {
    val cute = cuteSubmodulePath / "src" / "main" / "scala"
    val fpeRoot = cuteSubmodulePath / "cute-fpe" / "fpe" / "src" / "main" / "scala" / "top"
    val fpeFiles = Seq(
      "CuteFpeConfig.scala",
      "CuteFpeParameters.scala",
      "CmpTree.scala",
      "FReducePE.scala",
      "FReduceTypes.scala",
      "FVecDecoder.scala",
      "MACPipes.scala",
      "PipeBundles.scala",
    ).map(fpeRoot / _)
    super.sources() ++ (fpeFiles :+ cute).map(PathRef(_))
  }
}
