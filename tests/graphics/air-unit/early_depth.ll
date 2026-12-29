; Fragment functions that allow and turn off the early depth test, in the form Apple's compiler gives them.
target triple = "air64_v29-apple-macosx27.2.0"

declare void @air.discard_fragment()

define <4 x float> @position() {
  ret <4 x float> <float 0.0, float 0.0, float 0.5, float 1.0>
}

define <4 x float> @plain() {
  ret <4 x float> splat (float 1.0)
}

define <4 x float> @discards(<4 x float> %in) {
entry:
  %x = extractelement <4 x float> %in, i64 0
  %cmp = fcmp olt float %x, 9.0
  br i1 %cmp, label %cut, label %done
cut:
  call void @air.discard_fragment()
  br label %done
done:
  ret <4 x float> splat (float 1.0)
}

define <{ <4 x float>, float }> @writes_depth(<4 x float> %in) {
  %x = extractelement <4 x float> %in, i64 0
  %d = fmul float %x, 1.562500e-02
  %r = insertvalue <{ <4 x float>, float }> <{ <4 x float> splat (float 1.0), float undef }>, float %d, 1
  ret <{ <4 x float>, float }> %r
}

!air.vertex = !{!0}
!air.fragment = !{!3, !4, !6}

!0 = !{ptr @position, !1, !{}}
!1 = !{!2}
!2 = !{!"air.position", !"air.arg_type_name", !"float4"}
!3 = !{ptr @plain, !9, !{}}
!4 = !{ptr @discards, !9, !5}
!5 = !{!11}
!6 = !{ptr @writes_depth, !7, !5}
!7 = !{!10, !8}
!8 = !{!"air.depth", !"air.depth_qualifier", !"air.any", !"air.arg_type_name", !"float"}
!9 = !{!10}
!10 = !{!"air.render_target", i32 0, i32 0, !"air.arg_type_name", !"float4"}
!11 = !{i32 0, !"air.position", !"air.center", !"air.no_perspective", !"air.arg_type_name", !"float4"}
