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
    Seq("du", "mmu").map(dir => PathRef(millSourcePath / "src" / "main" / "scala" / dir))
  }
}

/** Layer 2: AMU ISA definitions and AmuIsaUnit (`xsai.amu`) built on top of `XsaiDuCoreModule`.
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

/** Layer 3: CUTE matrix engine + CuteBackend + top assembly (`xsai.backend.cute`, `xsai.top`, `cute`) built on top of `XsaiAmuModule`. */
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
    val cuteBackend = srcRoot / "backend" / "cute"
    val top = srcRoot / "top"
    Seq(PathRef(cuteBackend), PathRef(top)) ++ cuteSources(cuteSubmodulePath)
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
    super.sources() ++ cuteSources(cuteSubmodulePath)
  }
}

def cuteSources(cuteSubmodulePath: os.Path): Seq[PathRef] = {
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
  (fpeFiles :+ cute).map(PathRef(_))
}
