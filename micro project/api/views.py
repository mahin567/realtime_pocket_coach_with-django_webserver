import json
from django.http import JsonResponse, HttpResponse
from django.views.decorators.csrf import csrf_exempt
from .models import PostureSession

def serialize_session(session):
    return {
        'id': session.id,
        'timestamp': session.timestamp.strftime('%Y-%m-%d %H:%M:%S'),
        'score': session.score,
        'spinal_angle_dev': round(session.spinal_angle_dev, 1),
        'distance_cm': round(session.distance_cm, 1),
        'state': session.state,
        'action_taken': session.action_taken,
        'notes': session.notes,
    }


@csrf_exempt
def posture_list(request):
    if request.method == 'GET':
        sessions = PostureSession.objects.all()[:100]
        data = [serialize_session(s) for s in sessions]
        return JsonResponse(data, safe=False)

    if request.method == 'POST':
        try:
            body = json.loads(request.body.decode('utf-8'))
            session = PostureSession.objects.create(
                score=body.get('score', 70),
                spinal_angle_dev=body.get('angle_dev', 0.0),
                distance_cm=body.get('dist', 0.0),
                state=body.get('state', 'GOOD'),
                action_taken=body.get('action_taken', ''),
                notes=body.get('notes', '')
            )
            return JsonResponse(serialize_session(session), status=201)
        except Exception as e:
            return JsonResponse({'error': str(e)}, status=400)

    return HttpResponse(status=405)


@csrf_exempt
def posture_detail(request, pk):
    try:
        session = PostureSession.objects.get(pk=pk)
    except PostureSession.DoesNotExist:
        return JsonResponse({'error': 'Not found'}, status=404)

    if request.method == 'GET':
        return JsonResponse(serialize_session(session))

    if request.method == 'DELETE':
        session.delete()
        return HttpResponse(status=204)

    return HttpResponse(status=405)

    